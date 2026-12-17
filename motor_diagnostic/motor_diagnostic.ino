#include <AFMotor.h>

constexpr uint8_t TEST_PWM = 160;
constexpr unsigned long RUN_MS = 800;
constexpr unsigned long COAST_MS = 750;

AF_DCMotor motors[] = {
  AF_DCMotor(1), AF_DCMotor(2), AF_DCMotor(3), AF_DCMotor(4)
};
constexpr uint8_t MOTOR_COUNT = sizeof(motors) / sizeof(motors[0]);
bool testComplete = false;

void releaseMotor(AF_DCMotor& motor) {
  motor.setSpeed(0);
  motor.run(RELEASE);
}

void pulseMotor(uint8_t index, uint8_t direction) {
  Serial.print(F("M"));
  Serial.print(index + 1);
  Serial.println(direction == FORWARD ? F(" FORWARD") : F(" BACKWARD"));

  AF_DCMotor& motor = motors[index];
  motor.run(direction);
  motor.setSpeed(TEST_PWM);
  delay(RUN_MS);
  releaseMotor(motor);
  delay(COAST_MS);
}

void setup() {
  for (AF_DCMotor& motor : motors) {
    releaseMotor(motor);
  }
  Serial.begin(115200);
  Serial.println(F("Motor diagnostic ready. Send t to start."));
}

void loop() {
  if (testComplete || Serial.available() == 0 || Serial.read() != 't') {
    return;
  }

  for (uint8_t index = 0; index < MOTOR_COUNT; ++index) {
    pulseMotor(index, FORWARD);
    pulseMotor(index, BACKWARD);
  }

  testComplete = true;
  Serial.println(F("Sequence complete. All motors released. Reset to repeat."));
}
