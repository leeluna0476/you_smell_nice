#include <Servo.h>

constexpr uint8_t kServoPin = 9;
constexpr uint8_t kFanPwmPin = 3;      // L9110 A-IA (Uno Timer2)
constexpr uint8_t kFanOtherPin = 4;   // L9110 A-IB, held LOW

// Calibrate these angles against the duct after mounting the servo horn.
constexpr uint8_t kActivatedCarbonAngle = 45;
constexpr uint8_t kZeoliteAngle = 135;
constexpr uint8_t kFanPwm = 255;  // Same duty cycle for both filters (0–255).
constexpr unsigned long kFanStopWaitMs = 350;
constexpr unsigned long kServoSettleMs = 700;

enum class Phase { Idle, WaitingForFanStop, WaitingForServo };

Servo rotorServo;
Phase phase = Phase::Idle;
unsigned long phaseStartedAt = 0;
uint8_t targetAngle = kActivatedCarbonAngle;
bool runFanAfterMove = false;

void printCommands() {
  Serial.println(F("a: activated carbon + fan | z: zeolite + fan"));
  Serial.println(F("1: activated carbon only  | 2: zeolite only"));
  Serial.println(F("s: stop fan and cancel queued start | ?: help"));
}

void selectFilter(uint8_t angle, bool startFan) {
  digitalWrite(kFanPwmPin, LOW);  // Also disables PWM on D3.
  targetAngle = angle;
  runFanAfterMove = startFan;
  phase = Phase::WaitingForFanStop;
  phaseStartedAt = millis();
}

void handleCommand(char command) {
  switch (command) {
    case 'a':
      selectFilter(kActivatedCarbonAngle, true);
      break;
    case 'z':
      selectFilter(kZeoliteAngle, true);
      break;
    case '1':
      selectFilter(kActivatedCarbonAngle, false);
      break;
    case '2':
      selectFilter(kZeoliteAngle, false);
      break;
    case 's':
      digitalWrite(kFanPwmPin, LOW);
      phase = Phase::Idle;
      Serial.println(F("Fan stopped."));
      break;
    case '?':
      printCommands();
      break;
    case '\r':
    case '\n':
      break;
    default:
      Serial.println(F("Unknown command. Send ? for help."));
      break;
  }
}

void updateFilter() {
  const unsigned long now = millis();
  const unsigned long elapsed = now - phaseStartedAt;

  if (phase == Phase::WaitingForFanStop && elapsed >= kFanStopWaitMs) {
    rotorServo.write(targetAngle);
    if (!rotorServo.attached()) {
      rotorServo.attach(kServoPin);
    }
    phase = Phase::WaitingForServo;
    phaseStartedAt = now;
  } else if (phase == Phase::WaitingForServo && elapsed >= kServoSettleMs) {
    phase = Phase::Idle;
    if (runFanAfterMove) {
      analogWrite(kFanPwmPin, kFanPwm);
    }
    Serial.print(F("Servo target (deg): "));
    Serial.println(targetAngle);
  }
}

void setup() {
  pinMode(kFanPwmPin, OUTPUT);
  pinMode(kFanOtherPin, OUTPUT);
  digitalWrite(kFanPwmPin, LOW);
  digitalWrite(kFanOtherPin, LOW);

  Serial.begin(115200);
  printCommands();
}

void loop() {
  while (Serial.available() > 0) {
    handleCommand(Serial.read());
  }
  updateFilter();
}
