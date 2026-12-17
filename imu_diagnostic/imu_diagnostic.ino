#include <Wire.h>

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
constexpr uint16_t CALIBRATION_SAMPLES = 200;
constexpr float GYRO_COUNTS_PER_DPS = 131.0f;
constexpr int16_t CALIBRATION_RATE_LIMIT = 25 * 131;
constexpr int16_t CALIBRATION_CHANGE_LIMIT = 2 * 131;

bool initialized = false;
bool calibrated = false;
bool haveRate = false;
bool havePrevious = false;
uint16_t biasSamples = 0;
int32_t biasSum = 0;
int16_t calibrationStart[3];
float biasZ = 0.0f;
float rateZ = 0.0f;
float previousRateZ = 0.0f;
float yaw = 0.0f;
uint32_t lastPollUs = 0;
uint32_t lastReportUs = 0;
uint32_t previousSampleUs = 0;
uint32_t dropped = 0;
const __FlashStringHelper* status;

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

void resetCalibration() {
  biasSamples = 0;
  biasSum = 0;
}

const __FlashStringHelper* dropSample(const __FlashStringHelper* reason) {
  ++dropped;
  havePrevious = false;
  if (!calibrated) {
    resetCalibration();
  }
  return reason;
}

const __FlashStringHelper* sampleGyro(uint32_t nowUs, bool gap) {
  haveRate = false;
  uint8_t flags;
  uint8_t bytes[6];
  if (!readRegisters(INT_STATUS, &flags, 1)) {
    return dropSample(F("i2c_error"));
  }
  if (!(flags & DATA_READY)) {
    return dropSample(F("no_data"));
  }
  if (!readRegisters(GYRO_XOUT_H, bytes, sizeof(bytes))) {
    return dropSample(F("i2c_error"));
  }

  int16_t raw[3];
  bool still = true;
  for (uint8_t axis = 0; axis < 3; ++axis) {
    const uint8_t offset = axis * 2;
    raw[axis] = static_cast<int16_t>((uint16_t(bytes[offset]) << 8) | bytes[offset + 1]);
    if (raw[axis] == INT16_MIN || raw[axis] == INT16_MAX) {
      return dropSample(F("gyro_saturated"));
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

  if (gap) {
    return dropSample(F("gap"));
  }

  if (!calibrated) {
    if (!still) {
      resetCalibration();
      return F("keep_still");
    }
    biasSum += raw[2];
    if (++biasSamples < CALIBRATION_SAMPLES) {
      return F("calibrating");
    }
    biasZ = float(biasSum) / CALIBRATION_SAMPLES;
    calibrated = true;
  }

  rateZ = (raw[2] - biasZ) / GYRO_COUNTS_PER_DPS;
  haveRate = true;
  if (havePrevious) {
    const float elapsed = (nowUs - previousSampleUs) * 0.000001f;
    yaw += 0.5f * (previousRateZ + rateZ) * elapsed;
  }
  previousSampleUs = nowUs;
  previousRateZ = rateZ;
  havePrevious = true;
  return F("ok");
}

void report() {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(status);
  Serial.print(',');
  if (haveRate) {
    Serial.print(rateZ, 3);
  }
  Serial.print(',');
  if (calibrated) {
    Serial.print(yaw, 3);
  }
  Serial.print(',');
  Serial.println(dropped);
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("ms,status,z_dps,yaw_deg,dropped"));
  Wire.begin();
  Wire.setWireTimeout(2500, true);
  delay(100);

  uint8_t identity;
  if (!readRegisters(WHO_AM_I, &identity, 1)) {
    status = F("init_i2c_error");
    return;
  }
  if (identity != 0x68) {
    status = F("id_mismatch");
    return;
  }

  // Run the sensor at 200 Hz so each 100 Hz host poll can read a fresh sample.
  if (!configureRegister(POWER_MGMT_1, 0x01) ||
      !configureRegister(POWER_MGMT_2, 0x00) ||
      !configureRegister(FILTER_CONFIG, 0x03) ||
      !configureRegister(SAMPLE_RATE_DIV, 4) ||
      !configureRegister(GYRO_CONFIG, 0x00) ||
      !configureRegister(INT_ENABLE, DATA_READY)) {
    status = F("init_config_error");
    return;
  }

  delay(100);
  lastPollUs = micros();
  initialized = true;
  status = F("calibrating");
}

void loop() {
  const uint32_t nowUs = micros();
  const uint32_t pollElapsed = nowUs - lastPollUs;
  if (initialized && pollElapsed >= SAMPLE_US) {
    lastPollUs = nowUs;
    status = sampleGyro(nowUs, pollElapsed > MAX_GAP_US);
  }
  if (nowUs - lastReportUs >= REPORT_US) {
    lastReportUs = nowUs;
    report();
  }
}
