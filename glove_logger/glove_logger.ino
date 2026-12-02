/*
 * ESP32 three-MPU6050 glove controller.
 * Bus A (Wire):  thumb 0x68 and pinkie 0x69, SDA 21 / SCL 22
 * Bus B (Wire1): wrist 0x68, SDA 19 / SCL 26
 *
 * Boot calibration: hold the hand flat and still for 2.5 seconds.
 * Runtime commands: 'z' captures a new neutral pose; 'c' recalibrates.
 * Wrist orientation and digit pinch directly drive five hobby servos.
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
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
#define SERVO_HZ          50
#define STATUS_HZ         10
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
#define GRIP_INVERT       false   // true maps open to closed and closed to open

// Per-axis mapping bounds in degrees (or normalized 0..1 grip). Swap an
// output min/max pair to reverse that servo's direction without changing code.
constexpr float YAW_IN_MIN = -60.0f, YAW_IN_MAX = 60.0f;
constexpr float YAW_OUT_MIN = 30.0f, YAW_OUT_MAX = 150.0f;
constexpr float PITCH_IN_MIN = -45.0f, PITCH_IN_MAX = 45.0f;
constexpr float PITCH_OUT_MIN = 40.0f, PITCH_OUT_MAX = 140.0f;
constexpr float ROLL_IN_MIN = -60.0f, ROLL_IN_MAX = 60.0f;
constexpr float ROLL_OUT_MIN = 30.0f, ROLL_OUT_MAX = 150.0f;
constexpr float GRIP_IN_MIN = 0.0f, GRIP_IN_MAX = 1.0f;
constexpr float CLAW_STAR_OUT_MIN = 30.0f, CLAW_STAR_OUT_MAX = 120.0f;
constexpr float CLAW_HEART_OUT_MIN = 150.0f, CLAW_HEART_OUT_MAX = 60.0f;

#define SERVO_CLAW_STAR_PIN  18
#define SERVO_CLAW_HEART_PIN 23
#define SERVO_BASE_PIN       27
#define SERVO_MIDDLE_PIN     33
#define SERVO_TOP_PIN        32

// Safe home posture: wrist axes centered and the dual claw fully open.
constexpr float HOME_CLAW_STAR = 30.0f;
constexpr float HOME_CLAW_HEART = 150.0f;
constexpr float HOME_BASE = 90.0f;
constexpr float HOME_MIDDLE = 90.0f;
constexpr float HOME_TOP = 90.0f;

#define SERVO_MIN_PULSE_US 500
#define SERVO_MAX_PULSE_US 2400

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
static const uint32_t SERVO_PERIOD_US = 1000000UL / SERVO_HZ;
static const uint32_t STATUS_PERIOD_US = 1000000UL / STATUS_HZ;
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
uint32_t nextServoUs = 0;
uint32_t nextStatusUs = 0;
uint32_t calibrationStartMs = 0;
uint8_t faultMask = 0;
float outputAngles[3] = {0, 0, 0};
float outputGrip = 0.0f;
bool outputInitialized = false;

Servo servo_claw_star;
Servo servo_claw_heart;
Servo servo_base;
Servo servo_middle;
Servo servo_top;

// Order matches status output: star claw, heart claw, base, middle, top.
float servoCommands[5] = {
  HOME_CLAW_STAR, HOME_CLAW_HEART, HOME_BASE, HOME_MIDDLE, HOME_TOP
};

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
  gx *= DEG_TO_RAD_F; gy *= DEG_TO_RAD_F; gz *= DEG_TO_RAD_F;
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

float mapFloat(float value, float inMin, float inMax, float outMin, float outMax) {
  if (fabsf(inMax - inMin) < 1.0e-6f) return outMin;
  float inputLow = fminf(inMin, inMax);
  float inputHigh = fmaxf(inMin, inMax);
  float clampedInput = constrain(value, inputLow, inputHigh);
  float mapped = outMin + (clampedInput - inMin) * (outMax - outMin) /
                           (inMax - inMin);
  return constrain(mapped, fminf(outMin, outMax), fmaxf(outMin, outMax));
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
    if (m.calibrationCount < 400) {
      Serial.printf("# WARNING: low calibration sample count for %s\n", m.name);
    }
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
  nextServoUs = now + SERVO_PERIOD_US;
  nextStatusUs = now + STATUS_PERIOD_US;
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
    if (command == 'z' && runState == RUNNING && faultMask == 0) captureZeroPose();
    else if (command == 'c') beginCalibration();
  }
}

// ------------------------ Control output --------------------------
float deadzonedEma(float input, float previous, float deadzone) {
  if (fabsf(input - previous) < deadzone) return previous;
  return EMA_ALPHA * input + (1.0f - EMA_ALPHA) * previous;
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
  grip = constrain(grip, 0.0f, 1.0f);
  if (GRIP_INVERT) grip = 1.0f - grip;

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

void setupServos() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servo_claw_star.setPeriodHertz(SERVO_HZ);
  servo_claw_heart.setPeriodHertz(SERVO_HZ);
  servo_base.setPeriodHertz(SERVO_HZ);
  servo_middle.setPeriodHertz(SERVO_HZ);
  servo_top.setPeriodHertz(SERVO_HZ);

  servo_claw_star.attach(SERVO_CLAW_STAR_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  servo_claw_heart.attach(SERVO_CLAW_HEART_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  servo_base.attach(SERVO_BASE_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  servo_middle.attach(SERVO_MIDDLE_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  servo_top.attach(SERVO_TOP_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);

  servo_claw_star.write((int)HOME_CLAW_STAR);
  servo_claw_heart.write((int)HOME_CLAW_HEART);
  servo_base.write((int)HOME_BASE);
  servo_middle.write((int)HOME_MIDDLE);
  servo_top.write((int)HOME_TOP);
}

void serviceServos() {
  // On any sensor fault, preserve the previous commands and PWM outputs.
  if (faultMask != 0) return;

  servoCommands[0] = mapFloat(outputGrip, GRIP_IN_MIN, GRIP_IN_MAX,
                              CLAW_STAR_OUT_MIN, CLAW_STAR_OUT_MAX);
  servoCommands[1] = mapFloat(outputGrip, GRIP_IN_MIN, GRIP_IN_MAX,
                              CLAW_HEART_OUT_MIN, CLAW_HEART_OUT_MAX);
  servoCommands[2] = mapFloat(outputAngles[2], YAW_IN_MIN, YAW_IN_MAX,
                              YAW_OUT_MIN, YAW_OUT_MAX);
  servoCommands[3] = mapFloat(outputAngles[1], PITCH_IN_MIN, PITCH_IN_MAX,
                              PITCH_OUT_MIN, PITCH_OUT_MAX);
  servoCommands[4] = mapFloat(outputAngles[0], ROLL_IN_MIN, ROLL_IN_MAX,
                              ROLL_OUT_MIN, ROLL_OUT_MAX);

  servo_claw_star.write((int)lroundf(servoCommands[0]));
  servo_claw_heart.write((int)lroundf(servoCommands[1]));
  servo_base.write((int)lroundf(servoCommands[2]));
  servo_middle.write((int)lroundf(servoCommands[3]));
  servo_top.write((int)lroundf(servoCommands[4]));
}

void logStatusIfReady() {
  char line[192];
  int length = snprintf(line, sizeof(line),
      "Roll: %.2f Pitch: %.2f Yaw: %.2f Grip: %.3f | "
      "servo_claw_star: %.0f servo_claw_heart: %.0f servo_base: %.0f "
      "servo_middle: %.0f servo_top: %.0f | faultMask: %u\n",
      outputAngles[0], outputAngles[1], outputAngles[2], outputGrip,
      servoCommands[0], servoCommands[1], servoCommands[2],
      servoCommands[3], servoCommands[4], (unsigned)faultMask);
  if (length <= 0 || length >= (int)sizeof(line)) return;
  // Dropping a diagnostic line is preferable to waiting for UART space in
  // the time-sensitive loop. At 921600 baud, normal output has ample margin.
  if (Serial.availableForWrite() >= length)
    Serial.write((const uint8_t *)line, (size_t)length);
}

// ------------------------- Arduino entry --------------------------
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(SERIAL_BAUD);
  Wire.begin(SDA_A, SCL_A, I2C_FREQ);
  Wire1.begin(SDA_B, SCL_B, I2C_FREQ);
  Wire.setTimeOut(5);
  Wire1.setTimeOut(5);
  for (int i = 0; i < NUM_IMU; ++i) {
    if (!initImu(imus[i]))
      Serial.printf("# WARNING: %s IMU init failed\n", imus[i].name);
  }
  setupServos();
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
    } else if (runState == RUNNING && faultMask == 0) {
      calculateControlValues();
    }
  }

  now = micros();
  if (runState == RUNNING && (int32_t)(now - nextServoUs) >= 0) {
    nextServoUs += SERVO_PERIOD_US;
    if ((int32_t)(now - nextServoUs) > (int32_t)SERVO_PERIOD_US)
      nextServoUs = now + SERVO_PERIOD_US;
    serviceServos();
  }

  now = micros();
  if (runState == RUNNING && (int32_t)(now - nextStatusUs) >= 0) {
    nextStatusUs += STATUS_PERIOD_US;
    if ((int32_t)(now - nextStatusUs) > (int32_t)STATUS_PERIOD_US)
      nextStatusUs = now + STATUS_PERIOD_US;
    logStatusIfReady();
  }
}
