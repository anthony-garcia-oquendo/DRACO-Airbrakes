#include <Arduino.h>
#include <cmath>
#include <cstdlib>

// Verificamos que la placa seleccionada sea el Teensy 4.1.
#if !defined(ARDUINO_TEENSY41)
#error "Selecciona Teensy 4.1 en Arduino IDE."
#endif

// Pin utilizado para enviar la señal PWM al servo desde el PCB.
constexpr uint8_t kServoPin = 9;

// Configuracion del PWM basada en las pruebas realizadas con el ESP32.
constexpr uint32_t kFrequencyHz = 50;
constexpr uint8_t kResolutionBits = 16;
constexpr uint32_t kDutyLevels = 1UL << kResolutionBits;

// Pulsos correspondientes a 0 y 180 grados del servo.
constexpr int kZeroPulseUs = 500;
constexpr int k180PulseUs = 2500;

// Recorrido maximo de los flaps y rotacion necesaria del servo.
// Valores obtenidos de Angulo_servo, celdas I5 e I11.
constexpr double kFullTravelMm = 38.1;
constexpr double kFullTravelDegrees = 78.04267425320056;

// Lookup table del area frontal total en in^2.
// Cada indice representa un porcentaje de apertura de 0 a 100%.
// Valores obtenidos de Area Frontal, celdas B4:B104.
constexpr float kFrontalAreaIn2[] = {
  28.9416f, 28.9416f, 28.9416f, 28.9416f, 28.9416f, 28.9416f, 29.0421f, 29.2113f,
  29.3874f, 29.5678f, 29.7519f, 29.9392f, 30.1295f, 30.3229f, 30.5210f, 30.7223f,
  30.9237f, 31.1250f, 31.3264f, 31.5278f, 31.7292f, 31.9308f, 32.1324f, 32.3340f,
  32.5356f, 32.7372f, 32.9388f, 33.1405f, 33.3421f, 33.5437f, 33.7453f, 33.9469f,
  34.1485f, 34.3501f, 34.5517f, 34.7534f, 34.9550f, 35.1566f, 35.3582f, 35.5598f,
  35.7614f, 35.9630f, 36.1647f, 36.3663f, 36.5679f, 36.7695f, 36.9711f, 37.1727f,
  37.3743f, 37.5760f, 37.7776f, 37.9792f, 38.1808f, 38.3824f, 38.5840f, 38.7856f,
  38.9873f, 39.1889f, 39.3905f, 39.5921f, 39.7937f, 39.9953f, 40.1969f, 40.3986f,
  40.6002f, 40.8018f, 41.0034f, 41.2050f, 41.4066f, 41.6082f, 41.8099f, 42.0115f,
  42.2131f, 42.4147f, 42.6163f, 42.8179f, 43.0195f, 43.2212f, 43.4228f, 43.6244f,
  43.8260f, 44.0289f, 44.2318f, 44.4347f, 44.6375f, 44.8404f, 45.0433f, 45.2462f,
  45.4491f, 45.6520f, 45.8548f, 46.0577f, 46.2606f, 46.4635f, 46.6664f, 46.8693f,
  47.0721f, 47.2750f, 47.4779f, 47.6808f, 47.8837f,
};

// Verificamos que la tabla tenga los 101 valores.
static_assert(sizeof(kFrontalAreaIn2) / sizeof(kFrontalAreaIn2[0]) == 101);

// Cambiamos el pulso hasta 10 us cada 20 ms para evitar
// cambios bruscos en la posicion solicitada al servo.
constexpr uint32_t kStepIntervalMs = 1000 / kFrequencyHz;
constexpr int kPulseStepUs = 10;

// Apagamos el PWM luego de 90 segundos sin comandos de posicion.
constexpr uint32_t kIdleTimeoutMs = 90000;

// Variables para mantener el estado del PWM y los pulsos.
bool pwmActive = false;
int currentPulseUs = kZeroPulseUs;
int targetPulseUs = kZeroPulseUs;

// Variables para controlar los intervalos de tiempo.
uint32_t lastStepMs = 0;
uint32_t lastCommandMs = 0;

// Buffer para almacenar los comandos del Serial Monitor.
char command[32];
size_t commandLength = 0;
bool commandTooLong = false;


// Desactivamos la señal PWM configurando el pin como entrada.
// Esto desconecta el PWM del pin sin apagar la alimentacion del servo.
void stopSignal() {
  pinMode(kServoPin, INPUT_PULLDOWN);
  pwmActive = false;
}


// Convertimos el pulse width en microsegundos
// al duty cycle digital que utiliza el Teensy.
void writePulse(int pulseUs) {
  const uint64_t scaledDuty =
      uint64_t(pulseUs) * kFrequencyHz * kDutyLevels;

  // Redondeamos el duty cycle al entero mas cercano.
  const uint32_t duty =
      (scaledDuty + 500000ULL) / 1000000ULL;

  // Enviamos el PWM y actualizamos el ultimo pulso aplicado.
  analogWrite(kServoPin, duty);
  currentPulseUs = pulseUs;
}


// Calculamos el area frontal correspondiente
// al porcentaje de apertura solicitado.
double frontalArea(double percent) {
  const int lower = static_cast<int>(percent);

  // Si estamos al 100%, utilizamos el ultimo valor de la tabla.
  if (lower == 100) {
    return kFrontalAreaIn2[100];
  }

  // Utilizamos interpolacion lineal para porcentajes decimales.
  const double fraction = percent - lower;

  return kFrontalAreaIn2[lower] +
         fraction * (kFrontalAreaIn2[lower + 1] -
                     kFrontalAreaIn2[lower]);
}


// Mostramos los comandos disponibles en el Serial Monitor.
void printHelp() {
  Serial.println("0 = cerrado (0 grados). Envia 0 primero con el servo desacoplado.");
  Serial.println("Escribe un porcentaje de recorrido, por ejemplo 5 o 5.5%.");
  Serial.println("x = apagar PWM. ? = ayuda.");
}


// Calculamos la posicion del servo a partir
// del porcentaje de apertura de los flaps.
void setOpening(double percent) {

  // Si el PWM esta apagado, debemos comenzar desde 0%.
  if (!pwmActive) {
    if (percent != 0.0) {
      Serial.println("PWM apagado. Envia 0 para comenzar.");
      return;
    }

    // Configuramos la resolucion y frecuencia del PWM en el Teensy.
    analogWriteResolution(kResolutionBits);
    analogWriteFrequency(kServoPin, kFrequencyHz);

    // Enviamos el pulso correspondiente a la posicion inicial.
    writePulse(kZeroPulseUs);
    pwmActive = true;
    lastStepMs = millis();
  }

  // Calculamos el angulo del servo y el recorrido radial
  // esperado de los flaps segun el porcentaje solicitado.
  const double angleDegrees = kFullTravelDegrees * percent / 100.0;
  const double radialMm = kFullTravelMm * percent / 100.0;

  // Convertimos el angulo al pulse width correspondiente.
  targetPulseUs = std::lround(kZeroPulseUs + angleDegrees *
                              (k180PulseUs - kZeroPulseUs) / 180.0);

  // Reiniciamos el contador de inactividad.
  lastCommandMs = millis();

  // Mostramos los valores calculados para comparar
  // los resultados teoricos con las pruebas fisicas.
  Serial.printf("Pedido: %.2f%% | Giro: %.2f deg | Recorrido: %.3f mm"
                " | Area esperada: %.4f in^2 | PWM objetivo: %d us\n",
                percent, angleDegrees, radialMm,
                frontalArea(percent), targetPulseUs);

  if (currentPulseUs == targetPulseUs) {
    Serial.printf("PWM aplicado: %d us\n", currentPulseUs);
  }
}


// Procesamos y validamos los comandos recibidos.
void handleCommand(const char* input) {

  // Ignoramos espacios al comienzo del comando.
  while (*input == ' ' || *input == '\t') {
    ++input;
  }

  // Convertimos el comando a un valor numerico.
  char* end = nullptr;
  const double percent = std::strtod(input, &end);

  // Si no es un numero, verificamos si es un comando especial.
  if (end == input) {
    if (*input == 'x' || *input == '?') {
      const char action = *input++;

      while (*input == ' ' || *input == '\t') {
        ++input;
      }

      if (*input == '\0') {

        // x apaga el PWM y ? muestra las instrucciones.
        if (action == 'x') {
          stopSignal();
          Serial.println("PWM apagado. La alimentacion del servo es independiente.");
        } else {
          printHelp();
        }

        return;
      }
    }

    Serial.println("Escribe un porcentaje de 0 a 100, x o ?.");
    return;
  }

  // Permitimos introducir valores con o sin el simbolo %.
  while (*end == ' ' || *end == '\t') {
    ++end;
  }

  if (*end == '%') {
    ++end;

    while (*end == ' ' || *end == '\t') {
      ++end;
    }
  }

  // Validamos que el porcentaje este entre 0 y 100
  // y que no contenga caracteres invalidos.
  if (*end != '\0' || !std::isfinite(percent) ||
      percent < 0.0 || percent > 100.0) {
    Serial.println("Porcentaje invalido. Usa un valor entre 0 y 100.");
    return;
  }

  setOpening(percent);
}


// Leemos los caracteres recibidos desde el Serial Monitor.
void readSerial() {
  const int incoming = Serial.read();

  if (incoming < 0 || incoming == '\r') {
    return;
  }

  // Procesamos el comando cuando recibimos un salto de linea.
  if (incoming == '\n') {
    if (commandTooLong) {
      Serial.println("Comando demasiado largo.");
    } else if (commandLength > 0) {
      command[commandLength] = '\0';
      handleCommand(command);
    }

    // Reiniciamos el buffer para recibir otro comando.
    commandLength = 0;
    commandTooLong = false;

  } else if (incoming == 0 ||
             commandLength >= sizeof(command) - 1) {

    // Evitamos exceder el tamaño del buffer.
    commandTooLong = true;

  } else {
    command[commandLength++] = static_cast<char>(incoming);
  }
}


// Configuracion inicial del Teensy.
void setup() {

  // Comenzamos con el PWM apagado.
  stopSignal();

  Serial.begin(115200);
  printHelp();
}


// Loop principal del programa.
void loop() {

  // Apagamos el PWM si se pierde la conexion Serial.
  // Tambien limpiamos cualquier comando que haya quedado incompleto.
  if (!Serial) {
    if (pwmActive) {
      stopSignal();
    }

    commandLength = 0;
    commandTooLong = false;
    return;
  }

  readSerial();

  if (!pwmActive) {
    return;
  }

  const uint32_t now = millis();

  // Apagamos el PWM si pasan 90 segundos sin recibir
  // un nuevo comando de posicion.
  if (now - lastCommandMs >= kIdleTimeoutMs) {
    stopSignal();
    Serial.println("PWM apagado tras 90 segundos sin comando de posicion.");
    return;
  }

  // Esperamos el intervalo establecido antes de actualizar
  // el pulso, siempre que no hayamos alcanzado el objetivo.
  if (currentPulseUs == targetPulseUs ||
      now - lastStepMs < kStepIntervalMs) {
    return;
  }

  lastStepMs = now;

  // Limitamos el cambio a 10 us por actualizacion para llegar
  // gradualmente al pulso objetivo sin sobrepasarlo.
  const int stepUs = constrain(targetPulseUs - currentPulseUs,
                               -kPulseStepUs, kPulseStepUs);

  // Actualizamos el PWM.
  writePulse(currentPulseUs + stepUs);

  // Notificamos cuando alcanzamos el pulso solicitado.
  if (currentPulseUs == targetPulseUs) {
    Serial.printf("PWM aplicado: %d us\n", currentPulseUs);
  }
}