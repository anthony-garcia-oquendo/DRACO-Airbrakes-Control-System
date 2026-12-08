#include <Arduino.h>

// Bench test for a GX3270BLS with its mechanical linkage disconnected.
// Power and signal compatibility must be verified on the actual PCB first.
constexpr uint8_t kSignalPin = 11;
constexpr uint32_t kFrequencyHz = 333;
constexpr uint32_t kCenterUs = 1500;
constexpr uint32_t kStepUs = 10;
constexpr uint32_t kMaxOffsetUs = 30;
constexpr uint8_t kResolutionBits = 12;
constexpr uint32_t kDutyLevels = 1UL << kResolutionBits;

bool outputActive = false;
uint32_t pulseUs = kCenterUs;
int pendingCommand = -1;
bool extraInput = false;

void stopSignal() {
  pinMode(kSignalPin, INPUT_PULLDOWN);
  outputActive = false;
}

void sendPulse() {
  const uint64_t scaledDuty = uint64_t(pulseUs) * kFrequencyHz * kDutyLevels;
  analogWrite(kSignalPin, (scaledDuty + 500000UL) / 1000000UL);
  Serial.print("Pulso solicitado (us): ");
  Serial.println(pulseUs);
}

void setup() {
  stopSignal();
  Serial.begin(115200);
}

void handleCommand(int command) {
  switch (command) {
    case 'c':
      if (!Serial) break;
      analogWriteResolution(kResolutionBits);
      analogWriteFrequency(kSignalPin, kFrequencyHz);
      pulseUs = kCenterUs;
      outputActive = true;
      sendPulse();
      break;
    case '+':
    case '-': {
      if (!outputActive) {
        Serial.println("Salida apagada. Envia c con el servo desacoplado.");
        break;
      }
      const uint32_t nextPulseUs = command == '+' ? pulseUs + kStepUs : pulseUs - kStepUs;
      if (nextPulseUs < kCenterUs - kMaxOffsetUs || nextPulseUs > kCenterUs + kMaxOffsetUs) {
        Serial.println("Limite de la prueba alcanzado.");
        break;
      }
      pulseUs = nextPulseUs;
      sendPulse();
      break;
    }
    case 'x':
      stopSignal();
      Serial.println("Senal apagada. El servo aun puede estar alimentado.");
      break;
    case '?':
      Serial.println("c = centro, + / - = paso pequeno, x = apagar senal");
      Serial.println(outputActive ? "Salida activa" : "Salida apagada");
      break;
    default:
      Serial.println("Envia un solo comando. Escribe ? para ver las opciones.");
      break;
  }
}

void loop() {
  if (!Serial) {
    if (outputActive) stopSignal();
    pendingCommand = -1;
    extraInput = false;
    return;
  }

  const int incoming = Serial.read();
  if (incoming < 0 || incoming == '\r') return;

  if (incoming == '\n') {
    if (pendingCommand >= 0) handleCommand(extraInput ? -1 : pendingCommand);
    pendingCommand = -1;
    extraInput = false;
  } else if (pendingCommand < 0) {
    pendingCommand = incoming;
  } else {
    extraInput = true;
  }
}
