/*
 * ESP32 three-MPU6050 glove -> 5-servo robot arm controller (v2, safety-first)
 *
 * Bus A (Wire):  thumb 0x68, pinkie 0x69   SDA 21 / SCL 22
 * Bus B (Wire1): wrist 0x68                SDA 19 / SCL 26
 *
 * STATE MACHINE
 *   WAITING      Boot state. Claw servos limp (detached). Nothing moves.
 *   COUNTDOWN    You get COUNTDOWN_MS to put your hand in the neutral pose.
 *   CALIBRATING  Hold still. Any motion restarts the hold window.
 *   RUNNING      Glove drives the arm. All servo motion is slew-limited.
 *   SAFE         Fault or kill switch. Claw opens then goes limp.
 *
 * CONTROLS
 *   Button (GPIO 34):  short press  WAITING/SAFE -> start calibration
 *                                   RUNNING      -> re-center (same as 'z')
 *                                   COUNTDOWN/CALIBRATING -> abort
 *                      long press   start full calibration from any state
 *   Serial:  'c' calibrate   'z' re-center   'r' read servos   'k' KILL (all limp)
 *            'b' base position (centered/default stance, WAITING/SAFE only)
 *            'h' help
 *            'x <deg>'  swing the arm (base servo)
 *            'y <deg>'  height/curl: middle + top joints together
 *            'x 90 y 100' sets both in one line (press Enter)
 *            'm <servo> <deg>' jog one raw servo (claw measuring etc.)
 *            b / x / y / m work in WAITING/SAFE only
 *
 * BEFORE FIRST USE: measure the real claw travel with 'm' (see the
 * CLAW_*_DEG constants) so the jaws can never press on each other.
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// =====================================================================
//                           USER CONFIGURATION
// =====================================================================

// ---- Pins ----
#define SDA_A 21
#define SCL_A 22
#define SDA_B 19
#define SCL_B 26

#define SERVO_CLAW_STAR_PIN  18
#define SERVO_CLAW_HEART_PIN 23
#define SERVO_BASE_PIN       27
#define SERVO_MIDDLE_PIN     33
#define SERVO_TOP_PIN        32

#define BUTTON_PIN      34   // input-only pin, needs an external pull resistor. -1 disables.
#define STATUS_LED_PIN  -1   // optional LED pin for state feedback. -1 disables.

// ---- Timing ----
#define I2C_FREQ          200000   // long glove wires: 200 kHz is safer than 400 kHz.
                                   // Do not go below ~200000 at 200 Hz sampling (bus time).
#define SERIAL_BAUD       921600
#define SAMPLE_HZ         200
#define SERVO_HZ          50
#define STATUS_HZ         10
#define COUNTDOWN_MS      4000     // time to get into the neutral pose
#define CALIBRATION_MS    2500     // how long you must hold still

// ---- Signal filtering ----
#define EMA_ALPHA         0.22f
#define DEADZONE_DEG      0.45f
#define DEADZONE_GRIP     0.012f
#define AHRS_KP           2.0f
#define ACCEL_TRUST_MIN_G 0.85f    // only let gravity correct tilt when total
#define ACCEL_TRUST_MAX_G 1.15f    // acceleration is near 1 g (not mid-jerk)

// ---- Grip (thumb vs pinkie relative rotation) ----
#define GRIP_OPEN_DEG     8.0f
#define GRIP_CLOSED_DEG   65.0f
#define GRIP_INVERT       false
#define GRIP_TILT_ONLY    1        // 1 = ignore yaw of each finger sensor (yaw drifts)
#define GRIP_MAX_CLOSE    1.0f     // 0..1 fraction of the claw's allowed closing travel

// ---- Wrist axis -> servo mapping (change these, not the logic) ----
#define AX_ROLL  0                 // rotation about sensor X
#define AX_PITCH 1                 // rotation about sensor Y
#define AX_YAW   2                 // rotation about sensor Z (no gravity reference!)
// Scheme: wrist roll (X) swings the whole arm; wrist pitch (Y) sets HEIGHT/CURL
// by driving the middle and top joints together.
#define BASE_AXIS    AX_ROLL
#define MIDDLE_AXIS  AX_PITCH
#define TOP_AXIS     AX_PITCH

#define ROLL_INVERT   1.0f         // +1 or -1 per axis
#define PITCH_INVERT  1.0f
#define YAW_INVERT    1.0f

// Yaw has no gravity reference on 6-axis IMUs, so it drifts. This high-pass
// ("washout") filter lets yaw gestures through but bleeds the drift away.
// Larger = holds a sweep longer. 0 disables it.
#define YAW_WASHOUT_TAU_S 4.0f

#define ROLL_LIMIT   90.0f
#define PITCH_LIMIT  90.0f
#define YAW_LIMIT    180.0f

// Arm mapping: input degrees -> servo degrees. Swap an out min/max to reverse.
constexpr float BASE_IN_MIN      = -60.0f, BASE_IN_MAX      =  60.0f;
constexpr float BASE_OUT_MIN     =  30.0f, BASE_OUT_MAX     = 150.0f;
constexpr float MIDDLE_IN_MIN    = -45.0f, MIDDLE_IN_MAX    =  45.0f;
constexpr float MIDDLE_OUT_MIN   =   0.0f, MIDDLE_OUT_MAX   = 180.0f;
constexpr float MIDDLE_SERVO_MIN =   0.0f, MIDDLE_SERVO_MAX = 180.0f;

// Top joint leveling / curling relative to middle joint:
// TOP_HORIZ_DEG: top servo angle (deg) at MIDDLE_HORIZ_DEG.
// TOP_COMP_SIGN: flip between +1.0f and -1.0f if top bends/levels the wrong way.
// TOP_LEVEL_GAIN: scale factor on middle-joint delta (try 0.5f .. 1.5f).
constexpr float TOP_HORIZ_DEG    =  90.0f;
constexpr float MIDDLE_HORIZ_DEG =  90.0f;
constexpr float TOP_COMP_SIGN    =  -1.0f;
constexpr float TOP_LEVEL_GAIN   =   1.0f;
constexpr float TOP_SERVO_MIN    =   0.0f;
constexpr float TOP_SERVO_MAX    = 180.0f;

// ---- Servo hard limits (commands can NEVER leave these ranges) ----
// Claw: OPEN is the relaxed-hand pose. CLOSED is the farthest the jaws may
// ever be commanded. Measure with 'm' and set them a few degrees inside the
// point where the jaws first touch each other or a stop.
constexpr float CLAW_STAR_OPEN_DEG   = 110.0f, CLAW_STAR_CLOSED_DEG  = 60.0f;
constexpr float CLAW_HEART_OPEN_DEG  =  60.0f, CLAW_HEART_CLOSED_DEG = 138.0f;

// Default "base position" (used by 'b' command and home defaults).
constexpr float BASE_CENTER_DEG   = 90.0f;
constexpr float MIDDLE_CENTER_DEG = 90.0f;
constexpr float TOP_CENTER_DEG    = TOP_HORIZ_DEG;

// Power-up pose for the arm joints (verify these are a safe resting pose).
constexpr float HOME_BASE   = BASE_CENTER_DEG;
constexpr float HOME_MIDDLE = MIDDLE_CENTER_DEG;
constexpr float HOME_TOP    = TOP_CENTER_DEG;

#define SERVO_MIN_PULSE_US 500
#define SERVO_MAX_PULSE_US 2400

// ---- Slew limits (degrees per second) ----
#define CLAW_RATE_DPS      120.0f
#define ARM_RATE_DPS       90.0f
#define STARTUP_RATE_DPS   30.0f   // used right after calibration / enabling
#define STARTUP_RAMP_MS    3000

// ---- Claw stall protection (software heat budget) ----
// Hobby servos give no stall feedback, so we estimate: time spent squeezing
// counts as heat, time relaxed cools. Over budget -> claw is forced open.
#define CLAW_HEAT_GRIP     0.5f    // grip level that counts as "squeezing"
#define CLAW_HEAT_LIMIT_S  12.0f
#define CLAW_COOL_RATE     0.5f    // cools at this multiple of real time

// ---- Fault handling and calibration checks ----
#define FAULT_TIMEOUT_MS        250   // sensor silent this long = fault
#define STALE_SAMPLES           200   // identical raw data this long = frozen IMU
// Stillness check works on a SMOOTHED jitter level, so single tremor spikes
// are ignored and only sustained movement restarts the hold. Raise these if
// calibration still restarts on a steady hand; lower them if it accepts motion.
#define CAL_GYRO_NOISE_DPS      8.0f  // smoothed gyro deviation limit (degrees per second)
#define CAL_ACCEL_NOISE_G       0.15f // smoothed accel-magnitude deviation limit
#define CAL_JITTER_ALPHA        0.05f // smoothing (about 100 ms at 200 Hz)
#define CLAW_RELEASE_TIMEOUT_MS 2000

// ---- Button ----
#define DEBOUNCE_MS    40
#define LONG_PRESS_MS  1200

// ---- MPU6050 configuration ----
#define ACCEL_RANGE_REG   0x08    // +-4 g
#define GYRO_RANGE_REG    0x08    // +-500 dps
#define DLPF_CFG          0x03    // 44 Hz

// =====================================================================
//                              CONSTANTS
// =====================================================================
#define NUM_IMU    3
#define IDX_THUMB  0
#define IDX_PINKIE 1
#define IDX_WRIST  2

enum ServoId { S_CLAW_STAR = 0, S_CLAW_HEART, S_BASE, S_MIDDLE, S_TOP, NUM_SERVOS };
enum RunState { ST_WAITING, ST_COUNTDOWN, ST_CALIBRATING, ST_RUNNING, ST_SAFE };

static const uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_HZ;
static const uint32_t SERVO_PERIOD_US  = 1000000UL / SERVO_HZ;
static const uint32_t STATUS_PERIOD_US = 1000000UL / STATUS_HZ;
static const float ACCEL_LSB_PER_G  = 16384.0f / (1 << (ACCEL_RANGE_REG >> 3));
static const float GYRO_LSB_PER_DPS = 131.0f / (1 << (GYRO_RANGE_REG >> 3));
static const float DEG_TO_RAD_F = 0.017453292519943295f;
static const float RAD_TO_DEG_F = 57.29577951308232f;

// =====================================================================
//                              DATA TYPES
// =====================================================================
struct Quaternion { float w, x, y, z; };

struct Imu {
  TwoWire *bus;
  uint8_t addr;
  const char *name;
  int16_t raw[6];            // ax ay az gx gy gz (last good sample)
  int16_t prevRaw[6];        // for frozen-sensor detection
  float gyroBias[3];         // dps
  float accelSum[3];         // g, summed during calibration
  float gyroSum[3];          // dps, summed during calibration
  uint32_t calCount;
  uint32_t staleCount;
  uint32_t lastGoodMs;
  bool readOk;
  Quaternion orientation;
  Quaternion zeroPose;
  float gyroJitter;          // smoothed deviation, calibration stillness check
  float accelJitter;
};

struct SlewServo {
  Servo drv;
  const char *name;
  uint8_t pin;
  float minDeg, maxDeg;      // hard limits, enforced on every write
  float scaleMaxDeg;         // max degrees mapped across pulse range (180 or 270)
  float maxRate;             // deg per second
  float current, target;
  bool attached;
};

// =====================================================================
//                              GLOBAL STATE
// =====================================================================
Imu imus[NUM_IMU] = {
  { &Wire,  0x68, "thumb",  {0}, {0}, {0}, {0}, {0}, 0, 0, 0, false, {1,0,0,0}, {1,0,0,0} },
  { &Wire,  0x69, "pinkie", {0}, {0}, {0}, {0}, {0}, 0, 0, 0, false, {1,0,0,0}, {1,0,0,0} },
  { &Wire1, 0x68, "wrist",  {0}, {0}, {0}, {0}, {0}, 0, 0, 0, false, {1,0,0,0}, {1,0,0,0} }
};

SlewServo servos[NUM_SERVOS];

RunState runState = ST_WAITING;
uint32_t nextSampleUs = 0, nextServoUs = 0, nextStatusUs = 0;
uint32_t previousSampleUs = 0, previousServoUs = 0;
uint32_t countdownEndMs = 0, calWindowStartMs = 0, lastCalMsgMs = 0;
uint32_t rampUntilMs = 0, nextProbeMs = 0, clawReleaseDeadlineMs = 0;
int lastCountdownSec = -1;
uint8_t faultMask = 0;
bool clawReleasePending = false;

float outputAngles[3] = {0, 0, 0};   // roll, pitch, yaw after filtering
float outputGrip = 0.0f;
bool outputInitialized = false;
float yawPrevRaw = 0.0f, yawHighPass = 0.0f;
Quaternion digitZero = {1, 0, 0, 0};

float clawHeatS = 0.0f;
bool clawLockout = false;
int buttonIdleLevel = HIGH;

// =====================================================================
//                         QUATERNIONS AND AHRS
// =====================================================================
Quaternion qMultiply(const Quaternion &a, const Quaternion &b) {
  return { a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
           a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
           a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
           a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w };
}

Quaternion qConjugate(const Quaternion &q) { return {q.w, -q.x, -q.y, -q.z}; }

void normalizeQuaternion(Quaternion &q) {
  float n2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
  if (n2 < 1.0e-12f || !isfinite(n2)) { q = {1, 0, 0, 0}; return; }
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

// Remove the heading (yaw) part of an orientation, keeping only tilt.
// Tilt is what gravity can verify, so this part never drifts.
Quaternion stripYaw(const Quaternion &q) {
  float roll, pitch, yaw;
  quaternionToEuler(q, roll, pitch, yaw);
  float h = -yaw * DEG_TO_RAD_F * 0.5f;
  Quaternion qzInv = { cosf(h), 0.0f, 0.0f, sinf(h) };
  Quaternion r = qMultiply(qzInv, q);
  normalizeQuaternion(r);
  return r;
}

void mahonyUpdate(Imu &m, float gx, float gy, float gz,
                  float ax, float ay, float az, float dt) {
  Quaternion &q = m.orientation;
  gx *= DEG_TO_RAD_F; gy *= DEG_TO_RAD_F; gz *= DEG_TO_RAD_F;
  float accelNorm = sqrtf(ax*ax + ay*ay + az*az);
  // Gravity only corrects tilt when the sensor is not being accelerated by
  // the hand. During a jerk, trust the gyro alone.
  if (isfinite(accelNorm) && accelNorm > ACCEL_TRUST_MIN_G && accelNorm < ACCEL_TRUST_MAX_G) {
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
  Quaternion d = qMultiply(q, {0, gx, gy, gz});
  q.w += d.w * halfDt; q.x += d.x * halfDt;
  q.y += d.y * halfDt; q.z += d.z * halfDt;
  normalizeQuaternion(q);
}

float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

float mapFloat(float v, float inMin, float inMax, float outMin, float outMax) {
  if (fabsf(inMax - inMin) < 1.0e-6f) return outMin;
  float c = constrain(v, fminf(inMin, inMax), fmaxf(inMin, inMax));
  float mapped = outMin + (c - inMin) * (outMax - outMin) / (inMax - inMin);
  return constrain(mapped, fminf(outMin, outMax), fmaxf(outMin, outMax));
}

// =====================================================================
//                              MPU6050 I/O
// =====================================================================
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
  ok &= writeReg(m, 0x6B, 0x01);       // wake, gyro-X PLL clock
  ok &= writeReg(m, 0x19, 0x00);       // 1 kHz base rate
  ok &= writeReg(m, 0x1A, DLPF_CFG);
  ok &= writeReg(m, 0x1B, GYRO_RANGE_REG);
  ok &= writeReg(m, 0x1C, ACCEL_RANGE_REG);
  return ok;
}

// On failure raw[] is untouched, so the last valid sample is retained.
bool readImu(Imu &m) {
  TwoWire &bus = *m.bus;
  bus.beginTransmission(m.addr);
  bus.write(0x3B);
  bool ok = bus.endTransmission(false) == 0;
  if (ok) ok = bus.requestFrom(m.addr, (uint8_t)14) == 14;
  if (ok) {
    int16_t s[7];
    for (int i = 0; i < 7; ++i) {
      uint8_t hi = bus.read(), lo = bus.read();
      s[i] = (int16_t)(((uint16_t)hi << 8) | lo);
    }
    m.raw[0] = s[0]; m.raw[1] = s[1]; m.raw[2] = s[2];
    m.raw[3] = s[4]; m.raw[4] = s[5]; m.raw[5] = s[6];
  }
  m.readOk = ok;
  return ok;
}

// Read plus frozen-sensor detection. A browned-out MPU6050 can reset into
// sleep and keep returning identical bytes while every read "succeeds".
bool updateImu(Imu &m, uint32_t nowMs) {
  bool ok = readImu(m);
  if (!ok) return false;
  if (memcmp(m.raw, m.prevRaw, sizeof(m.raw)) == 0) ++m.staleCount;
  else m.staleCount = 0;
  memcpy(m.prevRaw, m.raw, sizeof(m.raw));
  if (m.staleCount >= STALE_SAMPLES) {
    Serial.printf("# WARNING: %s IMU data frozen, re-initializing\n", m.name);
    initImu(m);
    m.staleCount = 0;
    m.readOk = false;
    return false;
  }
  m.lastGoodMs = nowMs;
  return true;
}

// =====================================================================
//                        SLEW-LIMITED SERVO LAYER
// =====================================================================
float degToUs(float deg, float maxDeg = 180.0f) {
  float span = (maxDeg > 1.0f) ? maxDeg : 180.0f;
  deg = constrain(deg, 0.0f, span);
  return SERVO_MIN_PULSE_US + (deg / span) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US);
}

void initServo(SlewServo &s, const char *name, uint8_t pin,
               float limA, float limB, float rate, float scaleMaxDeg = 180.0f) {
  s.name = name; s.pin = pin;
  s.minDeg = fminf(limA, limB);
  s.maxDeg = fmaxf(limA, limB);
  s.scaleMaxDeg = scaleMaxDeg;
  s.maxRate = rate;
  s.current = s.target = 0.0f;
  s.attached = false;
}

void servoAttach(SlewServo &s, float startDeg) {
  if (s.attached) return;
  startDeg = constrain(startDeg, s.minDeg, s.maxDeg);
  s.drv.setPeriodHertz(SERVO_HZ);
  s.drv.attach(s.pin, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  s.current = s.target = startDeg;
  s.attached = true;
  s.drv.writeMicroseconds((int)lroundf(degToUs(startDeg, s.scaleMaxDeg)));
}

// Detached = no PWM = no torque = no heat.
void servoRelease(SlewServo &s) {
  if (!s.attached) return;
  s.drv.detach();
  s.attached = false;
}

void servoSetTarget(SlewServo &s, float deg) {
  s.target = constrain(deg, s.minDeg, s.maxDeg);
}

void servoUpdate(SlewServo &s, float dt, float rateCap) {
  if (!s.attached) return;
  float rate = fminf(s.maxRate, rateCap);
  float maxStep = rate * dt;
  float delta = s.target - s.current;
  if (fabsf(delta) <= maxStep) s.current = s.target;
  else s.current += (delta > 0.0f) ? maxStep : -maxStep;
  s.current = constrain(s.current, s.minDeg, s.maxDeg);
  s.drv.writeMicroseconds((int)lroundf(degToUs(s.current, s.scaleMaxDeg)));
}

void releaseClaws() {
  servoRelease(servos[S_CLAW_STAR]);
  servoRelease(servos[S_CLAW_HEART]);
  clawReleasePending = false;
}

void releaseAllServos() {
  for (int i = 0; i < NUM_SERVOS; ++i) servoRelease(servos[i]);
  clawReleasePending = false;
}

// Compute the top joint angle from the middle joint angle.
float computeTopForHorizontal(float midDeg) {
  float dMid = midDeg - MIDDLE_HORIZ_DEG;
  float targetTop = TOP_HORIZ_DEG + TOP_COMP_SIGN * TOP_LEVEL_GAIN * dMid;
  return constrain(targetTop, servos[S_TOP].minDeg, servos[S_TOP].maxDeg);
}

// Move the whole assembly into the default "base position".
void goBasePosition() {
  clawReleasePending = false;
  servoAttach(servos[S_CLAW_STAR],  CLAW_STAR_OPEN_DEG);
  servoAttach(servos[S_CLAW_HEART], CLAW_HEART_OPEN_DEG);
  servoAttach(servos[S_BASE],   BASE_CENTER_DEG);
  servoAttach(servos[S_MIDDLE], MIDDLE_CENTER_DEG);
  servoAttach(servos[S_TOP],    TOP_CENTER_DEG);

  servoSetTarget(servos[S_CLAW_STAR],  CLAW_STAR_OPEN_DEG);
  servoSetTarget(servos[S_CLAW_HEART], CLAW_HEART_OPEN_DEG);
  servoSetTarget(servos[S_BASE],   BASE_CENTER_DEG);
  servoSetTarget(servos[S_MIDDLE], MIDDLE_CENTER_DEG);
  servoSetTarget(servos[S_TOP],    TOP_CENTER_DEG);

  Serial.printf("# base pos -> base %.0f, mid %.0f, top %.0f deg\n",
                servos[S_BASE].target, servos[S_MIDDLE].target, servos[S_TOP].target);
}

// =====================================================================
//                         STATE TRANSITIONS
// =====================================================================
const char *stateName() {
  switch (runState) {
    case ST_WAITING:     return "WAITING";
    case ST_COUNTDOWN:   return "COUNTDOWN";
    case ST_CALIBRATING: return "CALIBRATING";
    case ST_RUNNING:     return "RUNNING";
    case ST_SAFE:        return "SAFE";
  }
  return "?";
}

// Claw opens, then goes limp. Arm joints keep holding (gravity would
// otherwise drop them). Use the 'k' kill command to release everything.
void enterSafe(const char *reason) {
  runState = ST_SAFE;
  Serial.printf("# SAFE: %s. Claw releasing. Press button or send 'c' to recalibrate.\n", reason);
  bool any = false;
  for (int id = S_CLAW_STAR; id <= S_CLAW_HEART; ++id) {
    if (servos[id].attached) {
      servoSetTarget(servos[id], id == S_CLAW_STAR ? CLAW_STAR_OPEN_DEG : CLAW_HEART_OPEN_DEG);
      any = true;
    }
  }
  clawReleasePending = any;
  clawReleaseDeadlineMs = millis() + CLAW_RELEASE_TIMEOUT_MS;
  nextProbeMs = millis() + 1000;
}

void killAll() {
  releaseAllServos();
  runState = ST_SAFE;
  Serial.println("# KILL: all servos released (limp). Press button or send 'c' to restart.");
  nextProbeMs = millis() + 1000;
}

void beginCountdown() {
  releaseClaws();
  runState = ST_COUNTDOWN;
  countdownEndMs = millis() + COUNTDOWN_MS;
  lastCountdownSec = -1;
  faultMask = 0;
  Serial.println("# Get into the NEUTRAL pose (hand flat), then hold STILL.");
}

void restartCalibrationWindow() {
  for (int i = 0; i < NUM_IMU; ++i) {
    memset(imus[i].accelSum, 0, sizeof(imus[i].accelSum));
    memset(imus[i].gyroSum, 0, sizeof(imus[i].gyroSum));
    imus[i].calCount = 0;
    imus[i].gyroJitter = 0.0f;
    imus[i].accelJitter = 0.0f;
  }
  calWindowStartMs = millis();
}

void beginCalibrationSampling() {
  runState = ST_CALIBRATING;
  restartCalibrationWindow();
  for (int i = 0; i < NUM_IMU; ++i) {
    memset(imus[i].gyroBias, 0, sizeof(imus[i].gyroBias));
    imus[i].orientation = {1, 0, 0, 0};
    imus[i].lastGoodMs = millis();
    imus[i].staleCount = 0;
  }
  nextSampleUs = micros();
  previousSampleUs = 0;
  Serial.println("# CALIBRATING... hold still.");
}

Quaternion currentDigitRelative() {
  Quaternion thumb = imus[IDX_THUMB].orientation;
  Quaternion pinkie = imus[IDX_PINKIE].orientation;
  if (GRIP_TILT_ONLY) { thumb = stripYaw(thumb); pinkie = stripYaw(pinkie); }
  return qMultiply(qConjugate(pinkie), thumb);
}

void captureZeroPose() {
  for (int i = 0; i < NUM_IMU; ++i) imus[i].zeroPose = imus[i].orientation;
  digitZero = currentDigitRelative();
  outputAngles[0] = outputAngles[1] = outputAngles[2] = outputGrip = 0.0f;
  yawPrevRaw = 0.0f;
  yawHighPass = 0.0f;
  outputInitialized = true;
}

void startRunning() {
  runState = ST_RUNNING;
  clawHeatS = 0.0f;
  clawLockout = false;
  servoAttach(servos[S_CLAW_STAR],  CLAW_STAR_OPEN_DEG);
  servoAttach(servos[S_CLAW_HEART], CLAW_HEART_OPEN_DEG);
  servoAttach(servos[S_BASE],   HOME_BASE);
  servoAttach(servos[S_MIDDLE], HOME_MIDDLE);
  servoAttach(servos[S_TOP],    HOME_TOP);
  rampUntilMs = millis() + STARTUP_RAMP_MS;
  uint32_t now = micros();
  nextSampleUs = now + SAMPLE_PERIOD_US;
  nextServoUs = now + SERVO_PERIOD_US;
  nextStatusUs = now + STATUS_PERIOD_US;
  previousSampleUs = 0;
  previousServoUs = now;
  Serial.println("# READY (arm eases in slowly)");
}

void finishCalibration() {
  for (int i = 0; i < NUM_IMU; ++i) {
    Imu &m = imus[i];
    if (m.calCount < 100) {
      Serial.printf("# ERROR: too few samples from %s. Counts: thumb %lu pinkie %lu wrist %lu"
                    " (expected about %lu). Send 'q' for a link test, 'i' for a bus scan.\n",
                    m.name, (unsigned long)imus[0].calCount, (unsigned long)imus[1].calCount,
                    (unsigned long)imus[2].calCount,
                    (unsigned long)(SAMPLE_HZ * CALIBRATION_MS / 1000));
      enterSafe("calibration failed");
      return;
    }
    float inv = 1.0f / m.calCount;
    for (int a = 0; a < 3; ++a) {
      m.gyroBias[a] = m.gyroSum[a] * inv;
      m.accelSum[a] *= inv;
    }
    m.orientation = orientationFromAccel(m.accelSum[0], m.accelSum[1], m.accelSum[2]);
    m.zeroPose = m.orientation;
  }
  captureZeroPose();
  startRunning();
}

// =====================================================================
//                        CALIBRATION SAMPLING
// =====================================================================
// Every sample is accumulated (tremor averages out to nearly nothing in the
// mean). Stillness is judged on a smoothed jitter level, not single samples.
// Returns true while the hand is still enough.
bool collectCalibrationSample(Imu &m) {
  float g[3], a[3];
  for (int axis = 0; axis < 3; ++axis) {
    a[axis] = m.raw[axis] / ACCEL_LSB_PER_G;
    g[axis] = m.raw[axis + 3] / GYRO_LSB_PER_DPS;
  }
  float aMag = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  float accelDev = fabsf(aMag - 1.0f);
  float gyroDev = 0.0f;
  if (m.calCount >= 20) {
    float inv = 1.0f / m.calCount;
    for (int axis = 0; axis < 3; ++axis)
      gyroDev = fmaxf(gyroDev, fabsf(g[axis] - m.gyroSum[axis] * inv));
  }
  m.gyroJitter  += CAL_JITTER_ALPHA * (gyroDev  - m.gyroJitter);
  m.accelJitter += CAL_JITTER_ALPHA * (accelDev - m.accelJitter);

  for (int axis = 0; axis < 3; ++axis) {
    m.accelSum[axis] += a[axis];
    m.gyroSum[axis] += g[axis];
  }
  ++m.calCount;
  return m.gyroJitter < CAL_GYRO_NOISE_DPS && m.accelJitter < CAL_ACCEL_NOISE_G;
}

// =====================================================================
//                          CONTROL COMPUTATION
// =====================================================================
float deadzonedEma(float input, float previous, float deadzone) {
  if (fabsf(input - previous) < deadzone) return previous;
  return EMA_ALPHA * input + (1.0f - EMA_ALPHA) * previous;
}

void calculateControlValues(float dt) {
  // Wrist angles relative to the neutral pose.
  Imu &wrist = imus[IDX_WRIST];
  Quaternion rel = qMultiply(qConjugate(wrist.zeroPose), wrist.orientation);
  float roll, pitch, yaw;
  quaternionToEuler(rel, roll, pitch, yaw);
  roll = wrap180(roll) * ROLL_INVERT;
  pitch = wrap180(pitch) * PITCH_INVERT;
  yaw = wrap180(yaw) * YAW_INVERT;

  // Yaw washout (high-pass): passes gestures, removes slow gyro drift.
  float dy = wrap180(yaw - yawPrevRaw);
  yawPrevRaw = yaw;
  if (YAW_WASHOUT_TAU_S > 0.0f) {
    float a = YAW_WASHOUT_TAU_S / (YAW_WASHOUT_TAU_S + dt);
    yawHighPass = a * (yawHighPass + dy);
  } else {
    yawHighPass = yaw;
  }

  float requested[3] = { roll, pitch, yawHighPass };
  float limits[3] = { ROLL_LIMIT, PITCH_LIMIT, YAW_LIMIT };

  // Grip from thumb-vs-pinkie relative rotation.
  Quaternion delta = qMultiply(qConjugate(digitZero), currentDigitRelative());
  normalizeQuaternion(delta);
  float scalar = constrain(fabsf(delta.w), 0.0f, 1.0f);
  float relAngle = 2.0f * acosf(scalar) * RAD_TO_DEG_F;
  float span = GRIP_CLOSED_DEG - GRIP_OPEN_DEG;
  float grip = span > 0.0f ? (relAngle - GRIP_OPEN_DEG) / span : 0.0f;
  grip = constrain(grip, 0.0f, 1.0f);
  if (GRIP_INVERT) grip = 1.0f - grip;

  if (!outputInitialized) {
    for (int a = 0; a < 3; ++a) outputAngles[a] = requested[a];
    outputGrip = grip;
    outputInitialized = true;
  } else {
    for (int a = 0; a < 3; ++a) {
      float f = deadzonedEma(requested[a], outputAngles[a], DEADZONE_DEG);
      outputAngles[a] = constrain(f, -limits[a], limits[a]);
    }
    outputGrip = constrain(deadzonedEma(grip, outputGrip, DEADZONE_GRIP), 0.0f, 1.0f);
  }
}

// Turn the filtered outputs into servo TARGETS (servoUpdate does the motion).
void updateServoTargets(float dt) {
  // --- claw heat budget ---
  float effGrip = clawLockout ? 0.0f : outputGrip;
  if (effGrip > CLAW_HEAT_GRIP) clawHeatS += dt;
  else clawHeatS = fmaxf(0.0f, clawHeatS - dt * CLAW_COOL_RATE);
  if (!clawLockout && clawHeatS > CLAW_HEAT_LIMIT_S) {
    clawLockout = true;
    Serial.println("# CLAW HEAT LIMIT: forcing claw open. Relax your grip to re-arm.");
  } else if (clawLockout && outputGrip < 0.15f && clawHeatS < 0.3f * CLAW_HEAT_LIMIT_S) {
    clawLockout = false;
    Serial.println("# claw re-armed");
  }

  float frac = clawLockout ? 0.0f : outputGrip * GRIP_MAX_CLOSE;
  servoSetTarget(servos[S_CLAW_STAR],
                 CLAW_STAR_OPEN_DEG + (CLAW_STAR_CLOSED_DEG - CLAW_STAR_OPEN_DEG) * frac);
  servoSetTarget(servos[S_CLAW_HEART],
                 CLAW_HEART_OPEN_DEG + (CLAW_HEART_CLOSED_DEG - CLAW_HEART_OPEN_DEG) * frac);
  servoSetTarget(servos[S_BASE],
                 mapFloat(outputAngles[BASE_AXIS], BASE_IN_MIN, BASE_IN_MAX,
                          BASE_OUT_MIN, BASE_OUT_MAX));

  float midTarget = mapFloat(outputAngles[MIDDLE_AXIS], MIDDLE_IN_MIN, MIDDLE_IN_MAX,
                             MIDDLE_OUT_MIN, MIDDLE_OUT_MAX);
  servoSetTarget(servos[S_MIDDLE], midTarget);
  servoSetTarget(servos[S_TOP], computeTopForHorizontal(midTarget));
}

void serviceServos() {
  uint32_t now = micros();
  float dt = (now - previousServoUs) * 1.0e-6f;
  previousServoUs = now;
  if (dt > 0.1f) dt = 0.1f;

  if (runState == ST_RUNNING) updateServoTargets(dt);

  float rateCap = (millis() < rampUntilMs) ? STARTUP_RATE_DPS : 1.0e6f;
  for (int i = 0; i < NUM_SERVOS; ++i) servoUpdate(servos[i], dt, rateCap);

  // After a fault, let the claw reach open, then cut power to it.
  if (clawReleasePending) {
    bool open = true;
    for (int id = S_CLAW_STAR; id <= S_CLAW_HEART; ++id)
      if (servos[id].attached && fabsf(servos[id].current - servos[id].target) > 0.5f) open = false;
    if (open || (int32_t)(millis() - clawReleaseDeadlineMs) >= 0) releaseClaws();
  }
}

// =====================================================================
//                      SERIAL, BUTTON, LED, STATUS
// =====================================================================
void printHelp() {
  Serial.println("# Commands: c=calibrate  z=re-center  b=base pos  r=read servos  k=KILL  h=help");
  Serial.println("#   x <deg> = arm rotation   y <deg> = curl/height   (e.g. x 90 y 100 + Enter)");
  Serial.println("#   i=scan I2C buses  q=link test (WAITING/SAFE only)");
  Serial.println("#   m <0-4> <deg> + Enter: jog servo (WAITING/SAFE only)");
  Serial.println("#   servos: 0=claw_star 1=claw_heart 2=base 3=middle 4=top");
  Serial.println("# Button: short=calibrate / re-center, long=force calibrate");
}

void printServoReadout() {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    const SlewServo &s = servos[i];
    Serial.printf("# [%d] %-10s att:%d cur:%.1f deg (%d us) tgt:%.1f deg [%.0f..%.0f]\n",
                  i, s.name, s.attached ? 1 : 0,
                  s.current, (int)lroundf(degToUs(s.current, s.scaleMaxDeg)),
                  s.target, s.minDeg, s.maxDeg);
  }
}

// 'i': list every I2C address that answers on each bus.
void scanBuses() {
  TwoWire *buses[2] = { &Wire, &Wire1 };
  const char *names[2] = { "Bus A (21/22)", "Bus B (19/26)" };
  for (int b = 0; b < 2; ++b) {
    char line[160];
    int n = snprintf(line, sizeof(line), "# scan %s:", names[b]);
    int found = 0;
    for (uint8_t addr = 1; addr < 127 && n > 0 && n < (int)sizeof(line) - 8; ++addr) {
      buses[b]->beginTransmission(addr);
      if (buses[b]->endTransmission() == 0) {
        n += snprintf(line + n, sizeof(line) - n, " 0x%02X", addr);
        ++found;
      }
    }
    if (!found) snprintf(line + n, sizeof(line) - n, " nothing found");
    Serial.println(line);
  }
  Serial.println("# expected: Bus A 0x68 0x69, Bus B 0x68");
}

// 'q': read each IMU 200 times and report how many reads succeed.
void linkTest() {
  for (int i = 0; i < NUM_IMU; ++i) {
    uint32_t t0 = millis();
    int good = 0;
    for (int k = 0; k < 200; ++k) {
      if (readImu(imus[i])) ++good;
      delayMicroseconds(1000);
    }
    Serial.printf("# link %s: %d / 200 reads ok in %lu ms\n",
                  imus[i].name, good, (unsigned long)(millis() - t0));
  }
}

void handleJog(const char *args) {
  if (runState != ST_WAITING && runState != ST_SAFE) {
    Serial.println("# jog only works in WAITING or SAFE");
    return;
  }
  int idx = -1;
  float deg = 0.0f;
  if (sscanf(args, "%d %f", &idx, &deg) != 2 || idx < 0 || idx >= NUM_SERVOS) {
    Serial.println("# usage: m <0-4> <deg>");
    return;
  }
  SlewServo &s = servos[idx];
  float clamped = constrain(deg, s.minDeg, s.maxDeg);
  if (clamped != deg)
    Serial.printf("# %s limited to [%.0f, %.0f]\n", s.name, s.minDeg, s.maxDeg);
  if (idx <= S_CLAW_HEART) clawReleasePending = false;
  if (!s.attached) servoAttach(s, clamped);
  servoSetTarget(s, clamped);
  Serial.printf("# jog %s -> %.0f deg\n", s.name, clamped);
}

// ---- x / y axis commands (WAITING/SAFE only) ----
void driveBase(float deg) {
  SlewServo &s = servos[S_BASE];
  float c = constrain(deg, s.minDeg, s.maxDeg);
  if (c != deg) Serial.printf("# x limited to [%.0f, %.0f]\n", s.minDeg, s.maxDeg);
  servoAttach(s, c);
  servoSetTarget(s, c);
  Serial.printf("# x (base) -> %.0f deg\n", c);
}

void driveHeight(float deg) {
  SlewServo &mid = servos[S_MIDDLE];
  SlewServo &top = servos[S_TOP];
  float m = constrain(deg, mid.minDeg, mid.maxDeg);
  if (m != deg) Serial.printf("# y limited to [%.0f, %.0f]\n", mid.minDeg, mid.maxDeg);
  float t = computeTopForHorizontal(m);
  servoAttach(mid, m);
  servoAttach(top, t);
  servoSetTarget(mid, m);
  servoSetTarget(top, t);
  Serial.printf("# y (height) -> middle %.0f, top %.0f deg\n", m, t);
}

void handleAxisLine(const char *line) {
  if (runState != ST_WAITING && runState != ST_SAFE) {
    Serial.println("# x / y only work in WAITING or SAFE");
    return;
  }
  const char *p = line;
  bool any = false;
  while (*p) {
    while (*p == ' ' || *p == '\t' || *p == ',') ++p;
    if (!*p) break;
    char c = *p++;
    char *end = nullptr;
    float v = (c == 'x' || c == 'y') ? strtof(p, &end) : 0.0f;
    if ((c != 'x' && c != 'y') || end == p) {
      Serial.println("# usage: x <deg>  y <deg>   (e.g. x 90 y 100)");
      return;
    }
    p = end;
    any = true;
    if (c == 'x') driveBase(v); else driveHeight(v);
  }
  if (!any) Serial.println("# usage: x <deg>  y <deg>   (e.g. x 90 y 100)");
}

void handleLine(const char *line) {
  if (line[0] == 'm') handleJog(line + 1);
  else handleAxisLine(line);
}

void handleSerial() {
  static bool lineMode = false;
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (lineMode) {
      if (ch == '\n' || ch == '\r') {
        buf[len] = 0; lineMode = false; len = 0;
        handleLine(buf);
      } else if (len < sizeof(buf) - 1) {
        buf[len++] = ch;
      }
      continue;
    }
    switch (ch) {
      case 'c': beginCountdown(); break;
      case 'z': if (runState == ST_RUNNING && faultMask == 0) captureZeroPose(); break;
      case 'r': printServoReadout(); break;
      case 'b':
        if (runState == ST_WAITING || runState == ST_SAFE) goBasePosition();
        else Serial.println("# b only works in WAITING or SAFE");
        break;
      case 'k':
      case '!': killAll(); break;
      case 'm':
      case 'x':
      case 'y': lineMode = true; buf[0] = ch; len = 1; break;
      case 'i': if (runState == ST_WAITING || runState == ST_SAFE) scanBuses(); break;
      case 'q': if (runState == ST_WAITING || runState == ST_SAFE) linkTest(); break;
      case 'h': printHelp(); break;
      default: break;
    }
  }
}

void onShortPress() {
  switch (runState) {
    case ST_RUNNING:
      if (faultMask == 0) { captureZeroPose(); Serial.println("# re-centered"); }
      break;
    case ST_COUNTDOWN:
    case ST_CALIBRATING:
      releaseClaws();
      runState = ST_WAITING;
      Serial.println("# aborted");
      break;
    default:
      beginCountdown();
      break;
  }
}

void onLongPress() { beginCountdown(); }

void handleButton() {
  if (BUTTON_PIN < 0) return;
  static bool lastRaw = false, stable = false, longFired = false;
  static uint32_t lastChange = 0, pressStart = 0;
  uint32_t now = millis();
  bool raw = (digitalRead(BUTTON_PIN) != buttonIdleLevel);
  if (raw != lastRaw) { lastRaw = raw; lastChange = now; }
  if ((now - lastChange) >= DEBOUNCE_MS && raw != stable) {
    stable = raw;
    if (stable) { pressStart = now; longFired = false; }
    else if (!longFired) onShortPress();
  }
  if (stable && !longFired && (now - pressStart) >= LONG_PRESS_MS) {
    longFired = true;
    onLongPress();
  }
}

void updateLed() {
  if (STATUS_LED_PIN < 0) return;
  uint32_t t = millis();
  bool on = false;
  switch (runState) {
    case ST_WAITING:     on = (t % 1000) < 500; break;
    case ST_COUNTDOWN:   on = (t % 250) < 125; break;
    case ST_CALIBRATING: on = true; break;
    case ST_RUNNING:     on = (t % 1000) < 40; break;
    case ST_SAFE:        on = (t % 120) < 60; break;
  }
  digitalWrite(STATUS_LED_PIN, on ? HIGH : LOW);
}

void updateCountdown() {
  int32_t left = (int32_t)(countdownEndMs - millis());
  if (left <= 0) { beginCalibrationSampling(); return; }
  int sec = (left + 999) / 1000;
  if (sec != lastCountdownSec) {
    lastCountdownSec = sec;
    Serial.printf("# %d...\n", sec);
  }
}

// In WAITING/SAFE, report sensor health once a second and retry init so
// wiring problems are visible before you ever start a calibration.
void probeImus() {
  uint32_t now = millis();
  if ((int32_t)(now - nextProbeMs) < 0) return;
  nextProbeMs = now + 1000;
  char line[96];
  int n = snprintf(line, sizeof(line), "# [%s] IMU:", stateName());
  for (int i = 0; i < NUM_IMU && n > 0 && n < (int)sizeof(line); ++i) {
    bool ok = readReg(imus[i], 0x75) >= 0;
    if (!ok) ok = initImu(imus[i]);
    n += snprintf(line + n, sizeof(line) - n, " %s=%s", imus[i].name, ok ? "OK" : "MISSING");
  }
  Serial.println(line);
}

void logStatusIfReady() {
  char line[200];
  int length = snprintf(line, sizeof(line),
      "RUN R:%.1f P:%.1f Y:%.1f G:%.2f | star:%.0f heart:%.0f base:%.0f mid:%.0f top:%.0f"
      " | heat:%.1f%s | fault:%u\n",
      outputAngles[0], outputAngles[1], outputAngles[2], outputGrip,
      servos[S_CLAW_STAR].current, servos[S_CLAW_HEART].current,
      servos[S_BASE].current, servos[S_MIDDLE].current, servos[S_TOP].current,
      clawHeatS, clawLockout ? "(LOCKED)" : "", (unsigned)faultMask);
  if (length <= 0 || length >= (int)sizeof(line)) return;
  if (Serial.availableForWrite() >= length)
    Serial.write((const uint8_t *)line, (size_t)length);
}

// =====================================================================
//                              SAMPLING
// =====================================================================
void sampleImus() {
  uint32_t sampleTime = micros();
  uint32_t nowMs = millis();
  float dt = SAMPLE_PERIOD_US * 1.0e-6f;
  if (previousSampleUs) {
    dt = (sampleTime - previousSampleUs) * 1.0e-6f;
    if (dt > 0.02f) dt = 0.02f;
  }
  previousSampleUs = sampleTime;

  faultMask = 0;
  bool moved = false;
  const Imu *movedBy = nullptr;
  bool ok[NUM_IMU];
  for (int i = 0; i < NUM_IMU; ++i) {
    ok[i] = updateImu(imus[i], nowMs);
    if ((uint32_t)(nowMs - imus[i].lastGoodMs) > FAULT_TIMEOUT_MS)
      faultMask |= (uint8_t)(1U << i);
  }
  if (faultMask != 0) {
    enterSafe("sensor fault");
    return;
  }

  for (int i = 0; i < NUM_IMU; ++i) {
    if (!ok[i]) continue;             // brief glitch: hold last state, skip this step
    Imu &m = imus[i];
    if (runState == ST_CALIBRATING) {
      if (!collectCalibrationSample(m)) {
        moved = true;
        movedBy = &m;
      }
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

  if (runState == ST_CALIBRATING) {
    if (moved) {
      restartCalibrationWindow();
      if ((uint32_t)(nowMs - lastCalMsgMs) > 700) {
        lastCalMsgMs = nowMs;
        Serial.printf("# movement on %s (gyro %.1f / %.1f dps, accel %.3f / %.2f g), restarting\n",
                      movedBy->name, movedBy->gyroJitter, (double)CAL_GYRO_NOISE_DPS,
                      movedBy->accelJitter, (double)CAL_ACCEL_NOISE_G);
      }
    } else if ((uint32_t)(nowMs - calWindowStartMs) >= CALIBRATION_MS) {
      finishCalibration();
    }
  } else if (runState == ST_RUNNING) {
    calculateControlValues(dt);
  }
}

// =====================================================================
//                            ARDUINO ENTRY
// =====================================================================
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(SERIAL_BAUD);
  delay(300);

  initServo(servos[S_CLAW_STAR],  "claw_star",  SERVO_CLAW_STAR_PIN,
            CLAW_STAR_OPEN_DEG, CLAW_STAR_CLOSED_DEG, CLAW_RATE_DPS, 180.0f);
  initServo(servos[S_CLAW_HEART], "claw_heart", SERVO_CLAW_HEART_PIN,
            CLAW_HEART_OPEN_DEG, CLAW_HEART_CLOSED_DEG, CLAW_RATE_DPS, 180.0f);
  initServo(servos[S_BASE],   "base",   SERVO_BASE_PIN,   BASE_OUT_MIN,     BASE_OUT_MAX,     ARM_RATE_DPS, 180.0f);
  initServo(servos[S_MIDDLE], "middle", SERVO_MIDDLE_PIN, MIDDLE_SERVO_MIN, MIDDLE_SERVO_MAX, ARM_RATE_DPS, 180.0f);
  initServo(servos[S_TOP],    "top",    SERVO_TOP_PIN,    TOP_SERVO_MIN,    TOP_SERVO_MAX,    ARM_RATE_DPS, TOP_SERVO_MAX);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  Wire.begin(SDA_A, SCL_A, I2C_FREQ);
  Wire1.begin(SDA_B, SCL_B, I2C_FREQ);
  Wire.setTimeOut(5);
  Wire1.setTimeOut(5);
  for (int i = 0; i < NUM_IMU; ++i) {
    if (!initImu(imus[i])) Serial.printf("# WARNING: %s IMU init failed\n", imus[i].name);
  }

  if (BUTTON_PIN >= 0) {
    pinMode(BUTTON_PIN, INPUT);
    delay(50);
    buttonIdleLevel = digitalRead(BUTTON_PIN);   // idle level = whatever it reads at boot
  }
  if (STATUS_LED_PIN >= 0) pinMode(STATUS_LED_PIN, OUTPUT);

  runState = ST_WAITING;
  nextServoUs = micros();
  previousServoUs = micros();
  nextProbeMs = millis() + 500;
  Serial.println("# Servos are LIMP until calibration finishes.");
  Serial.println("# Do not hold the button while powering on.");
  printHelp();
}

void loop() {
  handleSerial();
  handleButton();
  updateLed();

  uint32_t now = micros();

  if (runState == ST_COUNTDOWN) updateCountdown();

  if ((runState == ST_CALIBRATING || runState == ST_RUNNING) &&
      (int32_t)(now - nextSampleUs) >= 0) {
    nextSampleUs += SAMPLE_PERIOD_US;
    if ((int32_t)(now - nextSampleUs) > (int32_t)SAMPLE_PERIOD_US)
      nextSampleUs = now + SAMPLE_PERIOD_US;
    sampleImus();
  }

  now = micros();
  if ((int32_t)(now - nextServoUs) >= 0) {
    nextServoUs += SERVO_PERIOD_US;
    if ((int32_t)(now - nextServoUs) > (int32_t)SERVO_PERIOD_US)
      nextServoUs = now + SERVO_PERIOD_US;
    serviceServos();
  }

  now = micros();
  if (runState == ST_RUNNING && (int32_t)(now - nextStatusUs) >= 0) {
    nextStatusUs += STATUS_PERIOD_US;
    if ((int32_t)(now - nextStatusUs) > (int32_t)STATUS_PERIOD_US)
      nextStatusUs = now + STATUS_PERIOD_US;
    logStatusIfReady();
  }

  if (runState == ST_WAITING || runState == ST_SAFE) probeImus();
}