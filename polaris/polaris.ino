#include <AFMotor.h>
#include <Wire.h>
#include <stdio.h>

// Provisional bench settings. Confirm motor polarity and steering sign before driving.
constexpr uint8_t MOTOR_COUNT = 4;
constexpr uint8_t DRIVE_DIRECTION[MOTOR_COUNT] = {FORWARD, FORWARD, FORWARD, FORWARD};
constexpr int8_t CORRECTION_SIGN = 1;
constexpr uint8_t BASE_PWM = 100;
constexpr uint8_t MAX_PWM = 200;
constexpr float BASE_SLEW = 110.0f;       // PWM counts per second
constexpr float CORRECTION_SLEW = 190.0f;
constexpr float MAX_CORRECTION = 65.0f;
constexpr float KP = 1.4f;
constexpr float KI = 0.25f;
constexpr float KD = 0.20f;
constexpr float INTEGRAL_LIMIT = 30.0f;
constexpr uint32_t RUN_US = 4000000;
constexpr float START_RATE_DPS = 5.0f;
constexpr float ABORT_HEADING_DEG = 35.0f;
constexpr float DISTURBANCE_HEADING_DEG = 7.0f;
constexpr float DISTURBANCE_RATE_DPS = 10.0f;
constexpr uint32_t DISTURBANCE_HOLD_US = 200000;

static_assert(CORRECTION_SIGN == 1 || CORRECTION_SIGN == -1, "Use +1 or -1 for steering");
static_assert(BASE_PWM > 0 && BASE_PWM * 2 <= MAX_PWM, "Reserve differential PWM headroom");
static_assert(RUN_US > 0 && RUN_US <= 10000000UL, "Limit bench runs to 10 seconds");

constexpr uint8_t MPU_ADDRESS = 0x68;
constexpr uint8_t WHO_AM_I = 0x75;
constexpr uint8_t POWER_MGMT_1 = 0x6B;
constexpr uint8_t POWER_MGMT_2 = 0x6C;
constexpr uint8_t SAMPLE_RATE_DIV = 0x19;
constexpr uint8_t FILTER_CONFIG = 0x1A;
constexpr uint8_t GYRO_CONFIG = 0x1B;
constexpr uint8_t INT_ENABLE = 0x38;
constexpr uint8_t INT_STATUS = 0x3A;
constexpr uint8_t GYRO_XOUT_H = 0x43;
constexpr uint8_t DATA_READY = 0x01;

constexpr uint32_t SAMPLE_US = 10000;
constexpr uint32_t REPORT_US = 100000;
constexpr uint32_t MAX_GAP_US = 30000;
constexpr uint32_t IMU_SETTLE_US = 100000;
constexpr uint16_t CALIBRATION_SAMPLES = 200;
constexpr float GYRO_COUNTS_PER_DPS = 131.0f;
constexpr int16_t CALIBRATION_RATE_LIMIT = 25 * 131;
constexpr int16_t CALIBRATION_CHANGE_LIMIT = 2 * 131;

class HeadingController {
 public:
  void reset() {
    integral = 0.0f;
    correction = 0.0f;
  }

  float step(float error, float yawRate, float base, float elapsed) {
    const float authority = min(MAX_CORRECTION, min(base, MAX_PWM - base));
    const float slew = CORRECTION_SLEW * elapsed;
    const float low = max(-authority, correction - slew);
    const float high = min(authority, correction + slew);
    const float pd = KP * error - KD * yawRate;
    const float candidate = constrain(integral + KI * error * elapsed,
                                      -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
    if ((pd + candidate <= high || candidate < integral) &&
        (pd + candidate >= low || candidate > integral)) {
      integral = candidate;
    }
    correction = constrain(pd + integral, low, high);
    return correction;
  }

 private:
  float integral = 0.0f;
  float correction = 0.0f;
};

class FaultInjector {
 public:
  static bool apply(bool enabled, uint32_t runElapsedUs, const uint8_t* command, uint8_t* applied) {
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
      applied[i] = command[i];
    }
    if (!enabled || runElapsedUs < ONSET_US) {
      return false;
    }
    applied[MOTOR - 1] = uint16_t(command[MOTOR - 1]) * RETAINED_PERCENT / 100;
    return applied[MOTOR - 1] != command[MOTOR - 1];
  }

 private:
  static constexpr uint8_t MOTOR = 1;
  static constexpr uint8_t RETAINED_PERCENT = 55;
  static constexpr uint32_t ONSET_US = 1500000;
  static_assert(MOTOR >= 1 && MOTOR <= MOTOR_COUNT, "Select one shield motor");
  static_assert(RETAINED_PERCENT < 100, "Fault must reduce PWM");
  static_assert(ONSET_US > 0 && ONSET_US < RUN_US, "Set fault onset inside the run");
};

// Shield order is front-left, rear-left, rear-right, front-right.
AF_DCMotor motors[MOTOR_COUNT] = {
  AF_DCMotor(1, MOTOR12_1KHZ), AF_DCMotor(2, MOTOR12_1KHZ),
  AF_DCMotor(3), AF_DCMotor(4)
};
HeadingController controller;
uint8_t commandedPwm[MOTOR_COUNT];
uint8_t appliedPwm[MOTOR_COUNT];
uint8_t mode = 0;
bool runSelected = false;
bool running = false;
uint32_t runStartedUs = 0;
uint32_t stoppedRunMs = 0;
int16_t faultAtMs = -1;
float basePwm = 0.0f;
float correctionPwm = 0.0f;
PGM_P runStatus;

enum class ImuPhase : uint8_t { Starting, Settling, Polling, Failed };
ImuPhase imuPhase = ImuPhase::Starting;
uint32_t imuPhaseUs = 0;
bool calibrated = false;
bool haveSample = false;
uint16_t biasSamples = 0;
int32_t biasSum = 0;
int16_t calibrationStart[3];
float biasZ = 0.0f;
float rateZ = 0.0f;
float yaw = 0.0f;
uint32_t lastPollUs = 0;
uint32_t lastGoodUs = 0;
PGM_P sensorStatus;
bool disturbance = false;
uint32_t disturbanceUs = 0;

const char CSV_HEADER[] PROGMEM =
    "ms,mode,run,run_ms,fault_at_ms,yaw_deg_x10,yaw_dps_x10,error_deg_x10,correction_pwm_x10,"
    "cmd_m1,cmd_m2,cmd_m3,cmd_m4,applied_m1,applied_m2,applied_m3,applied_m4,disturbance,sensor\n";
char txBuffer[192];
static_assert(sizeof(CSV_HEADER) <= sizeof(txBuffer), "Header must fit the TX buffer");
uint8_t txLength = 0;
uint8_t txOffset = 0;
uint32_t lastReportUs = 0;

bool readRegisters(uint8_t reg, uint8_t* data, uint8_t count) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.getWireTimeoutFlag()) {
    return false;
  }
  if (Wire.requestFrom(MPU_ADDRESS, count) != count || Wire.getWireTimeoutFlag()) {
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) {
    data[i] = Wire.read();
  }
  return true;
}

bool configureRegister(uint8_t reg, uint8_t value) {
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  if (Wire.endTransmission() != 0 || Wire.getWireTimeoutFlag()) {
    return false;
  }
  uint8_t actual;
  return readRegisters(reg, &actual, 1) && actual == value;
}

bool initializeImu() {
  uint8_t identity;
  if (!readRegisters(WHO_AM_I, &identity, 1)) {
    sensorStatus = PSTR("init_i2c_error");
    return false;
  }
  if (identity != 0x68) {
    sensorStatus = PSTR("id_mismatch");
    return false;
  }
  if (!configureRegister(POWER_MGMT_1, 0x01) ||
      !configureRegister(POWER_MGMT_2, 0x00) ||
      !configureRegister(FILTER_CONFIG, 0x03) ||
      !configureRegister(SAMPLE_RATE_DIV, 4) ||
      !configureRegister(GYRO_CONFIG, 0x00) ||
      !configureRegister(INT_ENABLE, DATA_READY)) {
    sensorStatus = PSTR("init_config_error");
    return false;
  }
  return true;
}

void stopRun(PGM_P reason) {
  if (running) {
    stoppedRunMs = (micros() - runStartedUs) / 1000;
  }
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    motors[i].setSpeed(0);
    motors[i].run(RELEASE);
    commandedPwm[i] = 0;
    appliedPwm[i] = 0;
  }
  running = false;
  runSelected = false;
  basePwm = 0.0f;
  correctionPwm = 0.0f;
  controller.reset();
  runStatus = reason;
}

void enforceRunLimits(uint32_t nowUs) {
  if (!running) {
    return;
  }
  if (nowUs - runStartedUs >= RUN_US) {
    stopRun(PSTR("timeout"));
  } else if (!haveSample || nowUs - lastGoodUs > MAX_GAP_US) {
    sensorStatus = PSTR("stale");
    stopRun(PSTR("stale"));
  }
}

void drive(float elapsed) {
  basePwm = min(float(BASE_PWM), basePwm + BASE_SLEW * elapsed);
  correctionPwm = mode >= 3 ? controller.step(-yaw, rateZ, basePwm, elapsed) : 0.0f;
  const float steering = CORRECTION_SIGN * correctionPwm;
  const uint8_t left = uint8_t(constrain(basePwm - steering, 0.0f, float(MAX_PWM)) + 0.5f);
  const uint8_t right = uint8_t(constrain(basePwm + steering, 0.0f, float(MAX_PWM)) + 0.5f);
  commandedPwm[0] = commandedPwm[1] = left;
  commandedPwm[2] = commandedPwm[3] = right;

  const uint32_t outputUs = micros();
  enforceRunLimits(outputUs);
  if (!running) {
    return;
  }
  uint8_t nextPwm[MOTOR_COUNT];
  const bool reduced = FaultInjector::apply(mode == 2 || mode == 4,
                                            outputUs - runStartedUs, commandedPwm, nextPwm);
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    if (nextPwm[i] == appliedPwm[i]) {
      continue;
    }
    if (appliedPwm[i] == 0) {
      motors[i].run(DRIVE_DIRECTION[i]);
    }
    motors[i].setSpeed(nextPwm[i]);
    if (nextPwm[i] == 0) {
      motors[i].run(RELEASE);
    }
    appliedPwm[i] = nextPwm[i];
  }
  if (reduced && faultAtMs < 0) {
    faultAtMs = (micros() - runStartedUs) / 1000;
  }
}

void monitorDisturbance(uint32_t nowUs) {
  if (fabs(rateZ) >= DISTURBANCE_RATE_DPS ||
      (running && fabs(yaw) >= DISTURBANCE_HEADING_DEG)) {
    disturbance = true;
    disturbanceUs = nowUs;
  }
}

void resetCalibration() {
  biasSamples = 0;
  biasSum = 0;
}

void rejectSample(PGM_P reason) {
  haveSample = false;
  sensorStatus = reason;
  if (!calibrated) {
    resetCalibration();
  }
  if (running) {
    stopRun(PSTR("sensor_abort"));
  }
}

void sampleGyro(uint32_t nowUs) {
  uint8_t flags;
  uint8_t bytes[6];
  if (!readRegisters(INT_STATUS, &flags, 1)) {
    rejectSample(PSTR("i2c_error"));
    return;
  }
  if (!(flags & DATA_READY)) {
    rejectSample(PSTR("no_data"));
    return;
  }
  if (!readRegisters(GYRO_XOUT_H, bytes, sizeof(bytes))) {
    rejectSample(PSTR("i2c_error"));
    return;
  }

  int16_t raw[3];
  bool still = true;
  for (uint8_t axis = 0; axis < 3; ++axis) {
    const uint8_t offset = axis * 2;
    raw[axis] = static_cast<int16_t>((uint16_t(bytes[offset]) << 8) | bytes[offset + 1]);
    if (raw[axis] == INT16_MIN || raw[axis] == INT16_MAX) {
      rejectSample(PSTR("gyro_saturated"));
      return;
    }
    if (!calibrated) {
      if (biasSamples == 0) {
        calibrationStart[axis] = raw[axis];
      }
      const int32_t change = int32_t(raw[axis]) - calibrationStart[axis];
      still = still && raw[axis] >= -CALIBRATION_RATE_LIMIT && raw[axis] <= CALIBRATION_RATE_LIMIT &&
              change >= -CALIBRATION_CHANGE_LIMIT && change <= CALIBRATION_CHANGE_LIMIT;
    }
  }

  const uint32_t completedUs = micros();
  enforceRunLimits(completedUs);
  const uint32_t sampleGap = nowUs - lastGoodUs;
  if (haveSample && sampleGap > MAX_GAP_US) {
    rejectSample(PSTR("gap"));
    return;
  }
  if (!calibrated) {
    if (!still) {
      resetCalibration();
      sensorStatus = PSTR("keep_still");
      return;
    }
    biasSum += raw[2];
    if (++biasSamples < CALIBRATION_SAMPLES) {
      sensorStatus = PSTR("calibrating");
      return;
    }
    biasZ = float(biasSum) / CALIBRATION_SAMPLES;
    calibrated = true;
  }

  const float nextRateZ = (raw[2] - biasZ) / GYRO_COUNTS_PER_DPS;
  const uint32_t elapsedUs = running ? min(sampleGap, nowUs - runStartedUs) : sampleGap;
  const float elapsed = float(elapsedUs) * 0.000001f;
  if (haveSample) {
    yaw += 0.5f * (rateZ + nextRateZ) * elapsed;
  }
  rateZ = nextRateZ;
  haveSample = true;
  lastGoodUs = nowUs;
  sensorStatus = PSTR("ok");
  monitorDisturbance(nowUs);

  if (running && fabs(yaw) >= ABORT_HEADING_DEG) {
    stopRun(PSTR("heading_abort"));
  } else if (running) {
    drive(elapsed);
  }
}

void serviceImu(uint32_t nowUs) {
  if (imuPhase == ImuPhase::Starting && nowUs - imuPhaseUs >= IMU_SETTLE_US) {
    if (initializeImu()) {
      imuPhaseUs = micros();
      imuPhase = ImuPhase::Settling;
      sensorStatus = PSTR("settling");
    } else {
      imuPhase = ImuPhase::Failed;
    }
  } else if (imuPhase == ImuPhase::Settling && nowUs - imuPhaseUs >= IMU_SETTLE_US) {
    lastPollUs = nowUs;
    imuPhase = ImuPhase::Polling;
    sensorStatus = PSTR("calibrating");
  } else if (imuPhase == ImuPhase::Polling && nowUs - lastPollUs >= SAMPLE_US) {
    const uint32_t pollGap = nowUs - lastPollUs;
    lastPollUs = nowUs;
    if (pollGap > MAX_GAP_US) {
      rejectSample(PSTR("gap"));
      return;
    }
    sampleGyro(nowUs);
  }
}

void serviceCommands() {
  bool startRequested = false;
  bool stopRequested = false;
  for (uint8_t i = 0; i < 64 && Serial.available() > 0; ++i) {
    const int command = Serial.read();
    if (command == 'x') {
      stopRun(PSTR("stopped"));
      stopRequested = true;
    } else if (!running && !stopRequested && command >= '1' && command <= '4') {
      mode = command - '0';
      runSelected = true;
      startRequested = false;
      stoppedRunMs = 0;
      faultAtMs = -1;
      runStatus = PSTR("selected");
    } else if (!running && !stopRequested && command == 'g') {
      startRequested = true;
    }
  }

  if (!startRequested || stopRequested) {
    return;
  }
  const uint32_t nowUs = micros();
  if (!runSelected || !calibrated || !haveSample ||
      nowUs - lastGoodUs > MAX_GAP_US || fabs(rateZ) > START_RATE_DPS) {
    runStatus = PSTR("not_ready");
    return;
  }
  runSelected = false;
  yaw = 0.0f;
  disturbance = false;
  controller.reset();
  stoppedRunMs = 0;
  faultAtMs = -1;
  runStartedUs = nowUs;
  running = true;
  runStatus = PSTR("running");
}

long tenths(float value) {
  return long(constrain(value, -999999.0f, 999999.0f) * 10.0f);
}

void serviceTelemetry(uint32_t nowUs) {
  if (nowUs - lastReportUs >= REPORT_US) {
    lastReportUs = nowUs;
    if (txOffset == txLength) {
      const uint32_t runMs = running ? (nowUs - runStartedUs) / 1000 : stoppedRunMs;
      const int length = snprintf_P(
          txBuffer, sizeof(txBuffer),
          PSTR("%lu,%u,%S,%lu,%d,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u,%S\n"),
          (unsigned long)millis(), unsigned(mode), runStatus, (unsigned long)runMs, int(faultAtMs),
          tenths(yaw), tenths(rateZ), tenths(-yaw), tenths(correctionPwm),
          unsigned(commandedPwm[0]), unsigned(commandedPwm[1]),
          unsigned(commandedPwm[2]), unsigned(commandedPwm[3]),
          unsigned(appliedPwm[0]), unsigned(appliedPwm[1]),
          unsigned(appliedPwm[2]), unsigned(appliedPwm[3]),
          unsigned(disturbance), sensorStatus);
      if (length > 0 && size_t(length) < sizeof(txBuffer)) {
        txLength = length;
        txOffset = 0;
      }
    }
  }
  const int count = min(16, min(Serial.availableForWrite(), txLength - txOffset));
  if (count > 0) {
    txOffset += Serial.write(reinterpret_cast<const uint8_t*>(txBuffer + txOffset), count);
  }
}

void setup() {
  stopRun(PSTR("disarmed"));
  Serial.begin(115200);
  strcpy_P(txBuffer, CSV_HEADER);
  txLength = sizeof(CSV_HEADER) - 1;
  Wire.begin();
  Wire.setWireTimeout(2500, true);
  imuPhaseUs = micros();
  sensorStatus = PSTR("starting");
}

void loop() {
  serviceCommands();
  uint32_t nowUs = micros();
  enforceRunLimits(nowUs);
  serviceImu(nowUs);
  nowUs = micros();
  enforceRunLimits(nowUs);
  if (disturbance && nowUs - disturbanceUs >= DISTURBANCE_HOLD_US) {
    disturbance = false;
  }
  serviceTelemetry(nowUs);
}
