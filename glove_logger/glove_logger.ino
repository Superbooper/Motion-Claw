/*
 * ESP32 three-MPU6050 glove controller.
 * Bus A (Wire):  thumb 0x68 and pinkie 0x69, SDA 21 / SCL 22
 * Bus B (Wire1): wrist 0x68, SDA 19 / SCL 26
 *
 * Boot calibration: hold the hand flat and still for 2.5 seconds.
 * Runtime commands: 'z' captures a new neutral pose; 'c' recalibrates.
 * Output: $GLOVE,seq,roll,pitch,yaw,grip,fault*XX\n at OUTPUT_HZ.
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// ---------------------- Tuning configuration ----------------------
#define SDA_A 21
#define SCL_A 22
#define SDA_B 19
#define SCL_B 26

#define I2C_FREQ          400000
#define SERIAL_BAUD       921600
#define SAMPLE_HZ         200
#define OUTPUT_HZ         50
#define CALIBRATION_MS    2500

#define EMA_ALPHA         0.22f   // 0..1; higher follows motion faster
#define DEADZONE_DEG      0.45f   // hold last angle for smaller changes
#define DEADZONE_GRIP     0.012f  // hold last grip for smaller changes
#define GRIP_OPEN_DEG     8.0f    // thumb/pinkie relative rotation at open
#define GRIP_CLOSED_DEG   65.0f   // thumb/pinkie relative rotation at pinch/fist

#define ROLL_LIMIT        90.0f
#define PITCH_LIMIT       90.0f
#define YAW_LIMIT         180.0f
#define ROLL_INVERT       1.0f    // set each to +1 or -1 to tune direction
#define PITCH_INVERT      1.0f
#define YAW_INVERT        1.0f
#define GRIP_INVERT       1.0f

#define ACCEL_RANGE_REG   0x08    // MPU6050 ±4g
#define GYRO_RANGE_REG    0x08    // MPU6050 ±500 dps
#define DLPF_CFG          0x03    // 44 Hz

// Mahony proportional correction gain. Gyroscope integral feedback is not
// used because the measured stationary gyro bias is explicitly subtracted.
#define AHRS_KP           2.0f
// ------------------------------------------------------------------

#define NUM_IMU 3
#define IDX_THUMB  0
#define IDX_PINKIE 1
#define IDX_WRIST  2

static const uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_HZ;
static const uint32_t OUTPUT_PERIOD_US = 1000000UL / OUTPUT_HZ;
static const float ACCEL_LSB_PER_G = 16384.0f / (1 << (ACCEL_RANGE_REG >> 3));
static const float GYRO_LSB_PER_DPS = 131.0f / (1 << (GYRO_RANGE_REG >> 3));
static const float DEG_TO_RAD_F = 0.017453292519943295f;
static const float RAD_TO_DEG_F = 57.29577951308232f;

struct Quaternion { float w, x, y, z; };

struct Imu {
  TwoWire *bus;
  uint8_t addr;
  const char *name;
  int16_t raw[6];                 // ax, ay, az, gx, gy, gz; last good sample
  float gyroBias[3];              // dps
  float accelCalibration[3];      // g, accumulated during startup calibration
  uint32_t calibrationCount;
  bool readOk;
  Quaternion orientation;
  Quaternion zeroPose;
};

Imu imus[NUM_IMU] = {
  { &Wire,  0x68, "thumb",  {0}, {0}, {0}, 0, false, {1,0,0,0}, {1,0,0,0} },
  { &Wire,  0x69, "pinkie", {0}, {0}, {0}, 0, false, {1,0,0,0}, {1,0,0,0} },
  { &Wire1, 0x68, "wrist",  {0}, {0}, {0}, 0, false, {1,0,0,0}, {1,0,0,0} }
};

enum RunState { CALIBRATING, RUNNING };
RunState runState = CALIBRATING;
uint32_t nextSampleUs = 0;
uint32_t nextOutputUs = 0;
uint32_t calibrationStartMs = 0;
uint32_t sequenceNumber = 0;
uint8_t faultMask = 0;
float outputAngles[3] = {0, 0, 0};
float outputGrip = 0.0f;
bool outputInitialized = false;

// ---------------------- Quaternion and AHRS -----------------------
Quaternion qMultiply(const Quaternion &a, const Quaternion &b) {
  return { a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
           a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
           a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
           a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w };
}

Quaternion qConjugate(const Quaternion &q) { return {q.w, -q.x, -q.y, -q.z}; }

void normalizeQuaternion(Quaternion &q) {
  float n2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
  if (n2 < 1.0e-12f || !isfinite(n2)) { q = {1,0,0,0}; return; }
  float inv = 1.0f / sqrtf(n2);
  q.w *= inv; q.x *= inv; q.y *= inv; q.z *= inv;
}

Quaternion orientationFromAccel(float ax, float ay, float az) {
  float roll = atan2f(ay, az);
  float pitch = atan2f(-ax, sqrtf(ay*ay + az*az));
  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  Quaternion q = { cr*cp, sr*cp, cr*sp, -sr*sp };
  normalizeQuaternion(q);
  return q;
}

void mahonyUpdate(Imu &m, float gx, float gy, float gz,
                  float ax, float ay, float az, float dt) {
  Quaternion &q = m.orientation;
  float accelNorm = sqrtf(ax*ax + ay*ay + az*az);
  if (accelNorm > 1.0e-6f && isfinite(accelNorm)) {
    ax /= accelNorm; ay /= accelNorm; az /= accelNorm;
    float vx = 2.0f * (q.x*q.z - q.w*q.y);
    float vy = 2.0f * (q.w*q.x + q.y*q.z);
    float vz = q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z;
    float ex = ay*vz - az*vy;
    float ey = az*vx - ax*vz;
    float ez = ax*vy - ay*vx;
    gx += AHRS_KP * ex;
    gy += AHRS_KP * ey;
    gz += AHRS_KP * ez;
  }

  gx *= DEG_TO_RAD_F; gy *= DEG_TO_RAD_F; gz *= DEG_TO_RAD_F;
  float halfDt = 0.5f * dt;
  Quaternion derivative = qMultiply(q, {0, gx, gy, gz});
  q.w += derivative.w * halfDt;
  q.x += derivative.x * halfDt;
  q.y += derivative.y * halfDt;
  q.z += derivative.z * halfDt;
  normalizeQuaternion(q);
}

void quaternionToEuler(const Quaternion &q, float &roll, float &pitch, float &yaw) {
  float sinr = 2.0f * (q.w*q.x + q.y*q.z);
  float cosr = 1.0f - 2.0f * (q.x*q.x + q.y*q.y);
  float sinp = 2.0f * (q.w*q.y - q.z*q.x);
  float siny = 2.0f * (q.w*q.z + q.x*q.y);
  float cosy = 1.0f - 2.0f * (q.y*q.y + q.z*q.z);
  roll = atan2f(sinr, cosr) * RAD_TO_DEG_F;
  pitch = asinf(constrain(sinp, -1.0f, 1.0f)) * RAD_TO_DEG_F;
  yaw = atan2f(siny, cosy) * RAD_TO_DEG_F;
}

float wrap180(float angle) {
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

// ------------------------- MPU6050 I/O ----------------------------
bool writeReg(Imu &m, uint8_t reg, uint8_t val) {
  m.bus->beginTransmission(m.addr);
  m.bus->write(reg);
  m.bus->write(val);
  return m.bus->endTransmission() == 0;
}

int readReg(Imu &m, uint8_t reg) {
  m.bus->beginTransmission(m.addr);
  m.bus->write(reg);
  if (m.bus->endTransmission(false) != 0) return -1;
  if (m.bus->requestFrom(m.addr, (uint8_t)1) != 1) return -1;
  return m.bus->read();
}

bool initImu(Imu &m) {
  if (readReg(m, 0x75) < 0) return false;
  bool ok = true;
  ok &= writeReg(m, 0x6B, 0x01);       // wake, clock from gyro X PLL
  ok &= writeReg(m, 0x19, 0x00);       // 1 kHz base sample rate
  ok &= writeReg(m, 0x1A, DLPF_CFG);   // 44 Hz low-pass
  ok &= writeReg(m, 0x1B, GYRO_RANGE_REG);
  ok &= writeReg(m, 0x1C, ACCEL_RANGE_REG);
  return ok;
}

// On failure raw[] is untouched, so the most recent valid sample is retained.
bool readImu(Imu &m) {
  TwoWire &bus = *m.bus;
  bus.beginTransmission(m.addr);
  bus.write(0x3B);
  bool ok = bus.endTransmission(false) == 0;
  if (ok) ok = bus.requestFrom(m.addr, (uint8_t)14) == 14;
  if (ok) {
    int16_t sample[7];
    for (int i = 0; i < 7; ++i) {
      uint8_t hi = bus.read(), lo = bus.read();
      sample[i] = (int16_t)(((uint16_t)hi << 8) | lo);
    }
    m.raw[0] = sample[0]; m.raw[1] = sample[1]; m.raw[2] = sample[2];
    m.raw[3] = sample[4]; m.raw[4] = sample[5]; m.raw[5] = sample[6];
  }
  m.readOk = ok;
  return ok;
}

// -------------------- Calibration and commands -------------------
void beginCalibration() {
  runState = CALIBRATING;
  calibrationStartMs = millis();
  nextSampleUs = micros();
  for (int i = 0; i < NUM_IMU; ++i) {
    memset(imus[i].gyroBias, 0, sizeof(imus[i].gyroBias));
    memset(imus[i].accelCalibration, 0, sizeof(imus[i].accelCalibration));
    imus[i].calibrationCount = 0;
    imus[i].orientation = {1,0,0,0};
  }
  Serial.println("# CALIBRATING...");
}

void collectCalibrationSample(Imu &m) {
  if (!m.readOk) return;
  for (int axis = 0; axis < 3; ++axis) {
    m.accelCalibration[axis] += m.raw[axis] / ACCEL_LSB_PER_G;
    m.gyroBias[axis] += m.raw[axis + 3] / GYRO_LSB_PER_DPS;
  }
  ++m.calibrationCount;
}

void finishCalibration() {
  for (int i = 0; i < NUM_IMU; ++i) {
    Imu &m = imus[i];
    if (m.calibrationCount) {
      float invCount = 1.0f / m.calibrationCount;
      for (int axis = 0; axis < 3; ++axis) {
        m.gyroBias[axis] *= invCount;
        m.accelCalibration[axis] *= invCount;
      }
      m.orientation = orientationFromAccel(m.accelCalibration[0],
                                             m.accelCalibration[1],
                                             m.accelCalibration[2]);
    } else {
      m.orientation = {1,0,0,0};
    }
    m.zeroPose = m.orientation;
  }
  outputAngles[0] = outputAngles[1] = outputAngles[2] = outputGrip = 0.0f;
  outputInitialized = true;
  runState = RUNNING;
  uint32_t now = micros();
  nextSampleUs = now + SAMPLE_PERIOD_US;
  nextOutputUs = now + OUTPUT_PERIOD_US;
  Serial.println("# READY");
}

void captureZeroPose() {
  for (int i = 0; i < NUM_IMU; ++i) imus[i].zeroPose = imus[i].orientation;
  outputAngles[0] = outputAngles[1] = outputAngles[2] = outputGrip = 0.0f;
  outputInitialized = true;
}

void handleSerial() {
  while (Serial.available() > 0) {
    char command = (char)Serial.read();
    if (command == 'z' && runState == RUNNING) captureZeroPose();
    else if (command == 'c') beginCalibration();
  }
}

// ------------------------ Control output --------------------------
float deadzonedEma(float input, float previous, float deadzone) {
  float filtered = EMA_ALPHA * input + (1.0f - EMA_ALPHA) * previous;
  return fabsf(filtered - previous) < deadzone ? previous : filtered;
}

void calculateControlValues() {
  Imu &wrist = imus[IDX_WRIST];
  Quaternion wristRelative = qMultiply(qConjugate(wrist.zeroPose), wrist.orientation);
  float roll, pitch, yaw;
  quaternionToEuler(wristRelative, roll, pitch, yaw);
  float requested[3] = { wrap180(roll) * ROLL_INVERT,
                         wrap180(pitch) * PITCH_INVERT,
                         wrap180(yaw) * YAW_INVERT };
  float limits[3] = { ROLL_LIMIT, PITCH_LIMIT, YAW_LIMIT };
  float angleDeadzone = DEADZONE_DEG;

  Quaternion currentDigits = qMultiply(qConjugate(imus[IDX_PINKIE].orientation),
                                       imus[IDX_THUMB].orientation);
  Quaternion zeroDigits = qMultiply(qConjugate(imus[IDX_PINKIE].zeroPose),
                                    imus[IDX_THUMB].zeroPose);
  Quaternion digitDelta = qMultiply(qConjugate(zeroDigits), currentDigits);
  normalizeQuaternion(digitDelta);
  float scalar = constrain(fabsf(digitDelta.w), 0.0f, 1.0f);
  float relativeAngle = 2.0f * acosf(scalar) * RAD_TO_DEG_F;
  float span = GRIP_CLOSED_DEG - GRIP_OPEN_DEG;
  float grip = span > 0.0f ? (relativeAngle - GRIP_OPEN_DEG) / span : 0.0f;
  grip = constrain(grip * GRIP_INVERT, 0.0f, 1.0f);

  if (!outputInitialized) {
    outputAngles[0] = requested[0];
    outputAngles[1] = requested[1];
    outputAngles[2] = requested[2];
    outputGrip = grip;
    outputInitialized = true;
  } else {
    for (int axis = 0; axis < 3; ++axis) {
      float filtered = deadzonedEma(requested[axis], outputAngles[axis], angleDeadzone);
      outputAngles[axis] = constrain(filtered, -limits[axis], limits[axis]);
    }
    outputGrip = constrain(deadzonedEma(grip, outputGrip, DEADZONE_GRIP), 0.0f, 1.0f);
  }
}

void emitPacket() {
  char payload[112];
  int length = snprintf(payload, sizeof(payload), "GLOVE,%lu,%.2f,%.2f,%.2f,%.3f,%u",
                        (unsigned long)sequenceNumber++, outputAngles[0],
                        outputAngles[1], outputAngles[2], outputGrip,
                        (unsigned)faultMask);
  if (length <= 0 || length >= (int)sizeof(payload)) return;
  uint8_t checksum = 0;
  for (int i = 0; i < length; ++i) checksum ^= (uint8_t)payload[i];
  Serial.write('$');
  Serial.write((const uint8_t *)payload, length);
  Serial.write('*');
  char hex[3];
  snprintf(hex, sizeof(hex), "%02X", checksum);
  Serial.write((const uint8_t *)hex, 2);
  Serial.write('\n');
}

// ------------------------- Arduino entry --------------------------
void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire.begin(SDA_A, SCL_A, I2C_FREQ);
  Wire1.begin(SDA_B, SCL_B, I2C_FREQ);
  Wire.setTimeOut(5);
  Wire1.setTimeOut(5);
  for (int i = 0; i < NUM_IMU; ++i) initImu(imus[i]);
  beginCalibration();
}

void loop() {
  handleSerial();
  uint32_t now = micros();

  if ((int32_t)(now - nextSampleUs) >= 0) {
    nextSampleUs += SAMPLE_PERIOD_US;
    if ((int32_t)(now - nextSampleUs) > (int32_t)SAMPLE_PERIOD_US)
      nextSampleUs = now + SAMPLE_PERIOD_US;

    uint32_t sampleTime = micros();
    float dt = SAMPLE_PERIOD_US * 1.0e-6f;
    static uint32_t previousSampleUs = 0;
    if (previousSampleUs && runState == RUNNING) {
      dt = (sampleTime - previousSampleUs) * 1.0e-6f;
      if (dt > 0.02f) dt = 0.02f;
    }
    previousSampleUs = sampleTime;

    faultMask = 0;
    for (int i = 0; i < NUM_IMU; ++i) {
      Imu &m = imus[i];
      readImu(m);
      if (!m.readOk) {
        faultMask |= (uint8_t)(1U << i);
        continue;                    // retain orientation and last valid sample
      }
      if (runState == CALIBRATING) {
        collectCalibrationSample(m);
      } else {
        float gx = m.raw[3] / GYRO_LSB_PER_DPS - m.gyroBias[0];
        float gy = m.raw[4] / GYRO_LSB_PER_DPS - m.gyroBias[1];
        float gz = m.raw[5] / GYRO_LSB_PER_DPS - m.gyroBias[2];
        mahonyUpdate(m, gx, gy, gz,
                     m.raw[0] / ACCEL_LSB_PER_G,
                     m.raw[1] / ACCEL_LSB_PER_G,
                     m.raw[2] / ACCEL_LSB_PER_G, dt);
      }
    }

    if (runState == CALIBRATING &&
        (uint32_t)(millis() - calibrationStartMs) >= CALIBRATION_MS) {
      finishCalibration();
    } else if (runState == RUNNING) {
      calculateControlValues();
    }
  }

  now = micros();
  if (runState == RUNNING && (int32_t)(now - nextOutputUs) >= 0) {
    nextOutputUs += OUTPUT_PERIOD_US;
    if ((int32_t)(now - nextOutputUs) > (int32_t)OUTPUT_PERIOD_US)
      nextOutputUs = now + OUTPUT_PERIOD_US;
    emitPacket();
  }
}
