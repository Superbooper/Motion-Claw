/*
 * ESP32 three-MPU6050 glove -> robot arm controller (v14, selectable x source)
 *
 * Bus A (Wire):  thumb 0x68, pinkie 0x69   SDA 21 / SCL 22
 * Bus B (Wire1): wrist 0x68                SDA 19 / SCL 26
 *
 * CHANGES IN v14
 *   - New 'a' key toggles the SOURCE of x (azimuth):
 *       roll mode  (default): gravity-referenced wrist roll, as before.
 *       accel mode: the wrist accelerometer's raw X axis, straight: -X and +X
 *                   acceleration (relative to the neutral pose) swing the arm
 *                   either way, mapped linearly across the full 360 deg circle.
 *     In accel mode elevation also comes from the raw accelerometer Y axis
 *     (ACCEL_MODE_Y_FROM_ACCEL), because accelerometer X is the same signal as
 *     wrist pitch and could not drive both azimuth and elevation.
 *
 * CHANGES IN v13
 *   - Side flip is slower: FLIP_RATE_DPS is now 240 (was 1000, which meant "as fast
 *     as the servos can go"). Raise it for a snappier flip, lower it for a gentler one.
 *   - x input is locked while the arm is flipping. The azimuth that triggers a flip is
 *     latched, and the whole stand-up / swing / lean-out runs to that target. Glove,
 *     joystick or typed x input during the flip is ignored, then the arm goes to
 *     wherever the input is once the flip has finished. y (elevation) stays live for
 *     the lean-out. A safety timeout (FLIP_LOCK_TIMEOUT_MS) releases the lock if the
 *     arm is blocked and never arrives.
 *
 * CHANGES IN v12
 *   - Side flip (crossing the 180/360 seam) runs at FLIP_RATE_DPS for the whole
 *     stand-up / swing / lean-out sequence, and the phases overlap more
 *     (FLIP_VERTICAL_TOL_DEG / FLIP_BASE_TOL_DEG are wider).
 *   - Joystick mode never opens the claw by itself: the 12 s auto-open is gone, and a
 *     SAFE transition no longer releases the claw while the joystick is on.
 *
 * CHANGES IN v11 (glove reliability)
 *   - Wrist roll/pitch now come from the gravity vector only. Heading (yaw) has no
 *     reference without a magnetometer and drifts, and the old code let that drift
 *     leak into roll/pitch. This was the main cause of the inconsistent sensitivity.
 *   - Servo speed limits raised (base 180 deg/s, shoulder/elbow 150 deg/s).
 *   - I2C bus recovery: after 8 failed reads in a row the bus is cleared and reset.
 *   - Calibration: gyro-stillness threshold loosened (hand tremor was tripping it),
 *     and it gives up after 15 s instead of restarting forever.
 *   - Re-center (button / 'z') now waits 1.5 s so the press itself does not get
 *     captured as the neutral pose.
 *   - Status line shows sps (IMU samples per second) and i2c (bus resets).
 *
 * CHANGES IN v9
 *   - ENABLE_CLAW is now 1 (glove grip drives the claw)
 *   - PITCH_INVERT = -1 (elevation was backwards)
 *   - AZ_GAIN 3.0 with ROLL_LIMIT 60 (more sensitive azimuth, still a full 360)
 *   - New 'g' command: claw range test (open -> closed -> open)
 *
 * HOW 360 DEGREES WORKS WITH 180-DEGREE SERVOS
 *   The base servo only turns 0..180, but the shoulder (m3) can lean the arm
 *   to either side of vertical. Leaning one way at base angle b points the
 *   claw at azimuth b. Leaning the OTHER way at the same base angle points it
 *   at azimuth b + 180. So:
 *        azimuth 0..180   -> base = azimuth,        arm leans toward m3 = 0
 *        azimuth 180..360 -> base = azimuth - 180,  arm leans toward m3 = 180
 *   Changing sides is done safely: the arm stands up to vertical first, the
 *   base swings round while it is vertical, then the arm leans back out.
 *
 * ARM CONVENTIONS (measured on the real arm)
 *   m3 (shoulder): 0 = flat right, 80 = vertical, 180 = flat left
 *   m4 (elbow):    80 = centered; fully depressed without pushing the arm up
 *                  is 35 at the right extreme and 105 at the left extreme.
 *   LEVEL-CLAW MODE (CLAW_LEVEL_MODE 1, default): as the shoulder (m3) raises
 *   the arm, the elbow (m4) bends to keep the claw pointing horizontally
 *   outward. At y 90 the arm is an "L": lower arm vertical, claw horizontal.
 *   Geometry used: m4 = 80 means the elbow is straight, and one degree of m3
 *   or m4 turns the arm the same amount in the same sense. The claw's
 *   direction from vertical is  (m3 - 80) + (m4 - 80),  so for a level claw
 *   it must equal -90 (pointing right) or +90 (pointing left).
 *   Near the bottom of the y range the elbow bends further down (toward 35 on
 *   the right, 105 on the left) so the claw can reach low objects.
 *   Set CLAW_LEVEL_MODE 0 for the old table-based elbow (35 / 80 / 105).
 *
 * COMMANDS (serial, press Enter after x / y / m / t / g lines)
 *   x <deg>   azimuth 0..360 around the base
 *   y <deg>   elevation 0..90   (90 = straight up, 0 = lying flat)
 *   x 270 y 45    sets both
 *   b   arm to vertical (az 90, elev 90)       k or !  KILL, all servos limp
 *   c   calibrate glove                        z   re-center glove (1.5 s delay)
 *   r   print servo readout                    h   help
 *   a   toggle x source: roll  <->  raw accelerometer X (works any time)
 *   m <0-4> <deg>  jog one raw servo  (0 star, 1 heart, 2 base, 3 mid, 4 top)
 *   i   scan I2C   q   link test
 *   t [xStep [yStep [dwellMs]]]  RANGE TEST: sweeps y 90 -> 0 -> 90 at every x
 *        (default step 1 and 1 = every degree; 'k' stops it, 's' stops, 'p' pauses)
 *   g [stepPct [dwellMs]]  CLAW TEST: sweeps claw open -> closed -> open
 *        (default 10% steps, 400 ms dwell; 's' stops, 'k' kills)
 *   j   toggle HW-504 JOYSTICK backup control (recalibrates stick center, keep it centered)
 *        stick X = azimuth speed, stick Y = elevation speed, stick press = toggle claw
 *        works in WAITING or SAFE only (glove has priority while RUNNING)
 *   x / y / b / m / t / g only work in WAITING or SAFE.
 *
 * Button (GPIO 34): short = calibrate (or re-center while running),
 *                   long = force calibrate.
 *
 * The claw is ENABLED (ENABLE_CLAW 1). Set it to 0 to keep claw servos unpowered.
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

#define ENABLE_CLAW     1    // 0 = claw servos are never powered. 1 = glove grip drives them.

// ---- Joystick backup (HW-504 analog joystick module) ----
// Wiring: GND -> GND, +5V pin -> ESP32 3.3V (NOT 5V, the ADC pins are 3.3V only),
//         VRx -> GPIO 4, VRy -> GPIO 13, SW -> GPIO 15 (uses internal pull-up).
// Note: these are ADC2 pins. That is fine here because the sketch does not use WiFi.
// GPIO 2 is left free on purpose: it is a boot-strapping pin (and often the onboard LED).
// Stick deflection sets the SPEED of the arm (rate control), so it can circle 360 deg.
#define ENABLE_JOYSTICK    1
#define JOY_X_PIN          4
#define JOY_Y_PIN          13
#define JOY_SW_PIN         15
#define JOY_DEADZONE       0.12f    // fraction of full travel ignored around center
#define JOY_AZ_RATE_DPS    90.0f    // azimuth speed at full X deflection
#define JOY_ELEV_RATE_DPS  60.0f    // elevation speed at full Y deflection
#define JOY_X_INVERT       1.0f     // flip to -1.0 if pushing right turns the wrong way
#define JOY_Y_INVERT       1.0f     // flip to -1.0 if pushing up lowers the arm

// ---- Timing ----
#define I2C_FREQ          200000
#define SERIAL_BAUD       921600
#define SAMPLE_HZ         200
#define SERVO_HZ          50
#define STATUS_HZ         10
#define COUNTDOWN_MS      4000
#define CALIBRATION_MS    2500
#define CAL_MIN_SAMPLES   30
#define CAL_TIMEOUT_MS    15000    // give up if the glove cannot be held still this long
#define I2C_FAIL_RECOVER  8        // consecutive failed reads before the I2C bus is reset
#define RECENTER_DELAY_MS 1500     // wait after a re-center request before capturing neutral
#define PROFILE_READS     0        // 1 = print worst-case IMU read time once a second

// ---- Signal filtering ----
#define EMA_ALPHA         0.22f
#define DEADZONE_DEG      0.45f
#define DEADZONE_GRIP     0.012f
#define AHRS_KP           2.0f
#define ACCEL_TRUST_MIN_G 0.85f
#define ACCEL_TRUST_MAX_G 1.15f

// ---- Grip (thumb vs pinkie relative rotation) ----
#define GRIP_OPEN_DEG     8.0f
#define GRIP_CLOSED_DEG   65.0f
#define GRIP_INVERT       false
#define GRIP_TILT_ONLY    1
#define GRIP_MAX_CLOSE    1.0f
#define GRIP_AXIS         0        // 0 = bend about sensor X, 1 = about Y, -1 = any axis

// ---- Glove -> arm mapping ----
// Wrist ROLL (forearm twist) swings the arm around the base:
//     azimuth = AZ_CENTER_DEG + AZ_GAIN * roll
// With gain 3.0, +-60 deg of wrist roll covers the full 360 deg circle
// (keep ROLL_LIMIT = 180 / AZ_GAIN).
// Wrist PITCH (bend up/down) sets elevation: -PITCH_RANGE..+PITCH_RANGE -> 0..90.
// If a direction is backwards, flip the matching _INVERT to -1.0.
#define AZ_CENTER_DEG    90.0f     // azimuth when the wrist is at neutral
#define AZ_GAIN          3.0f
#define PITCH_RANGE_DEG  40.0f
#define ROLL_INVERT      1.0f
#define PITCH_INVERT    -1.0f
#define ROLL_LIMIT       60.0f
#define PITCH_LIMIT      90.0f

// ---- Alternate x source: raw accelerometer X (toggle with the 'a' key) ----
// Reads the wrist IMU's accelerometer straight (signed g, relative to the neutral
// pose). One caution: a still sensor's X reading is gravity along its X axis, which
// is the same thing as tilt about the Y axis (wrist pitch). That is why accel mode
// takes elevation from accelerometer Y instead (ACCEL_MODE_Y_FROM_ACCEL).
#define X_SOURCE_ACCEL_DEFAULT   0      // 1 = start in accelerometer-X mode
#define ACCEL_X_INVERT           1.0f   // flip to -1.0 if -X / +X acceleration turns the arm backwards
#define ACCEL_Y_INVERT           1.0f   // flip to -1.0 if elevation is backwards in accel mode
#define ACCEL_X_RANGE_G          0.85f  // +-g from neutral covers the full 360 deg circle (gain)
#define ACCEL_Y_RANGE_G          0.64f  // +-g from neutral covers elevation 0..90 (accel mode)
#define ACCEL_DEADZONE_G         0.03f  // ignore changes smaller than this
#define ACCEL_EMA_ALPHA          0.25f  // smoothing (higher = faster, noisier)
#define ACCEL_MODE_Y_FROM_ACCEL  1      // 1 = elevation from accelerometer Y in accel mode

// ---- Arm geometry (from your measurements) ----
constexpr float M3_FLAT_RIGHT  =   0.0f;   // shoulder: flat to the right
constexpr float M3_VERTICAL    =  80.0f;   // shoulder: straight up
constexpr float M3_FLAT_LEFT   = 180.0f;   // shoulder: flat to the left (physical end)
// On the flipped side the arm lies flat at the physical left end (180), so y 0
// reaches the same "all the way down" pose on both sides. (The two sides
// are not symmetric about 80: 80 degrees of travel on the right, 100 on the left.)
constexpr float M3_USABLE_LEFT = M3_FLAT_LEFT;

constexpr float M4_AT_FLAT_RIGHT = 35.0f;  // elbow at m3 = 0   (fully depressed, right)
constexpr float M4_AT_VERTICAL   = 80.0f;  // elbow at m3 = 80
constexpr float M4_AT_FLAT_LEFT  = 105.0f; // elbow at m3 = 180 (fully depressed, left)
constexpr float M4_TRIM_DEG      =  0.0f;  // add/subtract to nudge the elbow everywhere

// ---- Level-claw mode ----
#define CLAW_LEVEL_MODE        1       // 1 = elbow keeps the claw horizontal, 0 = old table
constexpr float M4_STRAIGHT         = 80.0f; // m4 when the upper arm is in line with the lower arm
constexpr float CLAW_LEVEL_TRIM_DEG =  0.0f; // + tilts the claw up toward the reach side, - down
constexpr float LEVEL_BLEND         =  1.0f; // 1 = fully level, 0 = elbow stays straight, between = partial
// Reaching low: as y drops toward 0 the elbow bends further down, from the
// level pose toward your measured limits (M4_AT_FLAT_RIGHT / M4_AT_FLAT_LEFT)
// so the claw can reach low objects. It is full at y 0 and fades out by this elevation.
constexpr float DEPRESS_FADE_ELEV_DEG = 45.0f; // 0 or less disables the extra depression
constexpr float DEPRESS_BLEND         =  1.0f; // 1 = go all the way to the limit at y 0, 0 = off

// Base servo angle <-> azimuth. Flip AZIMUTH_REVERSE if x 0 -> 90 -> 180
// sweeps the claw the wrong way round the circle. AZIMUTH_OFFSET_DEG rotates
// the whole circle (use it to make x 0 point where you want).
#define AZIMUTH_REVERSE      0
#define AZIMUTH_OFFSET_DEG   0.0f

// Side change behaviour
#define FLIP_HYST_DEG            4.0f   // dead-band around the 180/360 seams
#define FLIP_VERTICAL_TOL_DEG   10.0f   // base may start swinging once the arm is this close to vertical
#define FLIP_BASE_TOL_DEG       10.0f   // arm may start leaning out once the base is this close
#define FLIP_RATE_DPS          200.0f   // slew limit during a side flip (was 1000 = servo top speed)
#define FLIP_LOCK_TIMEOUT_MS   4000     // x lock never lasts longer than this (arm blocked / stuck)

// ---- Servo hard limits (commands never leave these) ----
constexpr float BASE_SERVO_MIN   = 0.0f, BASE_SERVO_MAX   = 180.0f;
constexpr float MIDDLE_SERVO_MIN = 0.0f, MIDDLE_SERVO_MAX = 180.0f;
constexpr float TOP_SERVO_MIN    = 0.0f, TOP_SERVO_MAX    = 180.0f;

// Claw: OPEN is the relaxed-hand pose, CLOSED the farthest jaws may ever go.
constexpr float CLAW_STAR_OPEN_DEG   = 110.0f, CLAW_STAR_CLOSED_DEG  =  60.0f;
constexpr float CLAW_HEART_OPEN_DEG  =  60.0f, CLAW_HEART_CLOSED_DEG = 138.0f;

// Power-up pose after calibration: arm vertical, base centered.
constexpr float HOME_BASE   = 90.0f;
constexpr float HOME_MIDDLE = M3_VERTICAL;
constexpr float HOME_TOP    = M4_AT_VERTICAL;

#define SERVO_MIN_PULSE_US 500
#define SERVO_MAX_PULSE_US 2400

// ---- Slew limits (degrees per second) ----
#define CLAW_RATE_DPS      120.0f
#define ARM_RATE_DPS       150.0f   // shoulder + elbow
#define BASE_RATE_DPS      180.0f   // base swing
#define STARTUP_RATE_DPS   30.0f
#define STARTUP_RAMP_MS    3000

// ---- Fault handling and calibration checks ----
#define FAULT_TIMEOUT_MS        250
#define STALE_SAMPLES           200
#define CAL_GYRO_NOISE_DPS      15.0f
#define CAL_ACCEL_NOISE_G       0.15f
#define CAL_JITTER_ALPHA        0.05f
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
  int16_t raw[6];
  int16_t prevRaw[6];
  float gyroBias[3];
  float accelSum[3];
  float gyroSum[3];
  uint32_t calCount;
  uint32_t staleCount;
  uint32_t lastGoodMs;
  bool readOk;
  Quaternion orientation;
  Quaternion zeroPose;
  float gyroJitter;
  float accelJitter;
  uint32_t failCount;      // consecutive failed reads
};

struct SlewServo {
  Servo drv;
  const char *name;
  uint8_t pin;
  float minDeg, maxDeg;
  float maxRate;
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

float outRoll = 0.0f, outPitch = 0.0f;   // filtered wrist angles (deg)
float outputGrip = 0.0f;
bool outputInitialized = false;
Quaternion digitZero = {1, 0, 0, 0};

// Arm planner state
bool armFlipped = false;        // which side the arm is leaning to
bool flipSettling = false;      // base is swinging while the arm stands vertical
bool flipBoost = false;         // a side flip is in progress: use FLIP_RATE_DPS
bool flipLocked = false;        // x input is ignored until the flip has finished
float flipLockAz = 90.0f;       // the azimuth that started the flip
uint32_t flipLockSinceMs = 0;
bool cmdActive = false;         // x / y command is holding a target
float cmdAz = 90.0f, cmdElev = 90.0f;
float curAz = 90.0f, curElev = 90.0f;

int buttonIdleLevel = HIGH;

// Joystick state
bool joyEnabled = false;
float joyCenterX = 2048.0f, joyCenterY = 2048.0f;
bool joyClawClosed = false;
uint32_t joyClawSinceMs = 0, joySwChangeMs = 0;
bool joySwRaw = false, joySwStable = false;

// Glove reliability state
uint32_t i2cRecoveries = 0;
uint32_t sampleCount = 0;
uint32_t calStartMs = 0;
bool recenterPending = false;
uint32_t recenterAtMs = 0;
float zeroTiltRoll = 0.0f, zeroTiltPitch = 0.0f;   // wrist tilt at the neutral pose

// Accelerometer x source
bool xSourceAccel = (X_SOURCE_ACCEL_DEFAULT != 0);
float accelX0 = 0.0f, accelY0 = 0.0f;              // raw wrist accel (g) at the neutral pose
float accelXFilt = 0.0f, accelYFilt = 0.0f;        // smoothed change from neutral (g)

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

// Remove heading (yaw), keep tilt only. Tilt is verified by gravity so it never drifts.
Quaternion stripYaw(const Quaternion &q) {
  float roll, pitch, yaw;
  quaternionToEuler(q, roll, pitch, yaw);
  float h = -yaw * DEG_TO_RAD_F * 0.5f;
  Quaternion qzInv = { cosf(h), 0.0f, 0.0f, sinf(h) };
  Quaternion r = qMultiply(qzInv, q);
  normalizeQuaternion(r);
  return r;
}

// Roll / pitch of a sensor from its gravity direction. Gravity is the one thing the
// accelerometer measures absolutely, so these never drift (unlike heading / yaw).
void tiltAngles(const Quaternion &q, float &rollDeg, float &pitchDeg) {
  float vx = 2.0f * (q.x*q.z - q.w*q.y);
  float vy = 2.0f * (q.w*q.x + q.y*q.z);
  float vz = q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z;
  rollDeg  = atan2f(vy, vz) * RAD_TO_DEG_F;
  pitchDeg = atan2f(-vx, sqrtf(vy*vy + vz*vz)) * RAD_TO_DEG_F;
}

void mahonyUpdate(Imu &m, float gx, float gy, float gz,
                  float ax, float ay, float az, float dt) {
  Quaternion &q = m.orientation;
  gx *= DEG_TO_RAD_F; gy *= DEG_TO_RAD_F; gz *= DEG_TO_RAD_F;
  float accelNorm = sqrtf(ax*ax + ay*ay + az*az);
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

float wrap360(float a) {
  float v = fmodf(a, 360.0f);
  if (v < 0.0f) v += 360.0f;
  return v;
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
  ok &= writeReg(m, 0x6B, 0x01);
  ok &= writeReg(m, 0x19, 0x00);
  ok &= writeReg(m, 0x1A, DLPF_CFG);
  ok &= writeReg(m, 0x1B, GYRO_RANGE_REG);
  ok &= writeReg(m, 0x1C, ACCEL_RANGE_REG);
  return ok;
}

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

// Clear a stuck I2C bus (a slave holding SDA low) and restart the driver.
void recoverBus(TwoWire &bus) {
  int sda = (&bus == &Wire1) ? SDA_B : SDA_A;
  int scl = (&bus == &Wire1) ? SCL_B : SCL_A;
  bus.end();
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; ++i) {
    digitalWrite(scl, LOW);  delayMicroseconds(5);
    digitalWrite(scl, HIGH); delayMicroseconds(5);
  }
  bus.begin(sda, scl, I2C_FREQ);
  bus.setTimeOut(5);
  ++i2cRecoveries;
}

bool updateImu(Imu &m, uint32_t nowMs) {
  bool ok = readImu(m);
  if (!ok) {
    if (++m.failCount >= I2C_FAIL_RECOVER) {
      recoverBus(*m.bus);
      for (int i = 0; i < NUM_IMU; ++i)
        if (imus[i].bus == m.bus) imus[i].failCount = 0;
      initImu(m);
      Serial.printf("# I2C bus reset (%s read failures), total resets %lu\n",
                    m.name, (unsigned long)i2cRecoveries);
    }
    return false;
  }
  m.failCount = 0;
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
float degToUs(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  return SERVO_MIN_PULSE_US + (deg / 180.0f) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US);
}

void initServo(SlewServo &s, const char *name, uint8_t pin,
               float limA, float limB, float rate) {
  s.name = name; s.pin = pin;
  s.minDeg = fminf(limA, limB);
  s.maxDeg = fmaxf(limA, limB);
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
  s.drv.writeMicroseconds((int)lroundf(degToUs(startDeg)));
}

void servoRelease(SlewServo &s) {
  if (!s.attached) return;
  s.drv.detach();
  s.attached = false;
}

void servoSetTarget(SlewServo &s, float deg) {
  s.target = constrain(deg, s.minDeg, s.maxDeg);
}

void servoUpdate(SlewServo &s, float dt, float rateCap, float rateOverride = 0.0f) {
  if (!s.attached) return;
  float rate = fminf(rateOverride > 0.0f ? rateOverride : s.maxRate, rateCap);
  float maxStep = rate * dt;
  float delta = s.target - s.current;
  if (fabsf(delta) <= maxStep) s.current = s.target;
  else s.current += (delta > 0.0f) ? maxStep : -maxStep;
  s.current = constrain(s.current, s.minDeg, s.maxDeg);
  s.drv.writeMicroseconds((int)lroundf(degToUs(s.current)));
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

// =====================================================================
//                    ARM PLANNER (360 deg from 180-deg servos)
// =====================================================================

// Elbow (m4) as a function of shoulder (m3): straight lines through the three
// poses you measured (right-flat, vertical, left-flat).
float topForMiddle(float m3) {
  float t;
  if (m3 <= M3_VERTICAL)
    t = mapFloat(m3, M3_FLAT_RIGHT, M3_VERTICAL, M4_AT_FLAT_RIGHT, M4_AT_VERTICAL);
  else
    t = mapFloat(m3, M3_VERTICAL, M3_FLAT_LEFT, M4_AT_VERTICAL, M4_AT_FLAT_LEFT);
  return constrain(t + M4_TRIM_DEG, servos[S_TOP].minDeg, servos[S_TOP].maxDeg);
}

// Level-claw elbow: choose m4 so the claw points horizontally outward on the
// side the arm is leaning to. Claw direction from vertical = lean + bend, where
// lean = m3 - 80 and bend = m4 - M4_STRAIGHT (same sense as m3).
float topForLevelClaw(float m3, bool flipped, float elev) {
  float lean = m3 - M3_VERTICAL;
  float clawDir = (flipped ? 90.0f : -90.0f) + (flipped ? -CLAW_LEVEL_TRIM_DEG : CLAW_LEVEL_TRIM_DEG);
  float bend = (clawDir - lean) * LEVEL_BLEND;
  float m4 = M4_STRAIGHT + bend + M4_TRIM_DEG;

  // Extra depression near the bottom of the y range, toward the measured limit.
  if (DEPRESS_FADE_ELEV_DEG > 0.0f && DEPRESS_BLEND > 0.0f) {
    float w = constrain(1.0f - elev / DEPRESS_FADE_ELEV_DEG, 0.0f, 1.0f) * DEPRESS_BLEND;
    float limit = flipped ? M4_AT_FLAT_LEFT : M4_AT_FLAT_RIGHT;
    m4 += w * (limit - m4);
  }
  return constrain(m4, servos[S_TOP].minDeg, servos[S_TOP].maxDeg);
}

float topForArm(float m3, bool flipped, float elev) {
  return CLAW_LEVEL_MODE ? topForLevelClaw(m3, flipped, elev) : topForMiddle(m3);
}

// Which side the arm should lean to for this azimuth, with a small dead-band
// so it does not chatter at the 180 / 360 seams.
bool desiredFlip(float az, bool currentlyFlipped) {
  const float h = FLIP_HYST_DEG;
  if (currentlyFlipped) return !(az < 180.0f - h && az >= h);
  return (az > 180.0f + h && az < 360.0f - h);
}

// Base servo angle that points the claw at this azimuth on the chosen side.
float baseForAzimuth(float az, bool flipped) {
  float a = wrap360(az + AZIMUTH_OFFSET_DEG);
  float b = flipped ? (a - 180.0f) : a;
  if (b > 270.0f) b -= 360.0f;       // tiny overshoot past the seam
  if (b < -90.0f) b += 360.0f;
  b = constrain(b, 0.0f, 180.0f);
  if (AZIMUTH_REVERSE) b = 180.0f - b;
  return constrain(b, servos[S_BASE].minDeg, servos[S_BASE].maxDeg);
}

// Shoulder angle for an elevation (0 flat .. 90 vertical) on the chosen side.
float middleForElevation(float elev, bool flipped) {
  float lean = 1.0f - constrain(elev, 0.0f, 90.0f) / 90.0f;   // 0 vertical, 1 flat
  float m = flipped ? (M3_VERTICAL + lean * (M3_USABLE_LEFT - M3_VERTICAL))
                    : (M3_VERTICAL - lean * (M3_VERTICAL - M3_FLAT_RIGHT));
  return constrain(m, servos[S_MIDDLE].minDeg, servos[S_MIDDLE].maxDeg);
}

// Plan and apply one control step for (azimuth, elevation). Safe to call every
// servo tick. Handles the side change: stand up -> swing base -> lean out.
// While a side change is in progress the azimuth is LOCKED to the value that
// started it, so input during the flip cannot redirect or skip through it.
void applyArm(float azDeg, float elevDeg) {
  float az = wrap360(azDeg);
  float elev = constrain(elevDeg, 0.0f, 90.0f);

  if (flipLocked) {
    if ((uint32_t)(millis() - flipLockSinceMs) > FLIP_LOCK_TIMEOUT_MS) flipLocked = false;  // safety
    else az = flipLockAz;
  }
  curAz = az; curElev = elev;

  bool first = !servos[S_BASE].attached || !servos[S_MIDDLE].attached || !servos[S_TOP].attached;
  bool want = desiredFlip(az, armFlipped);
  if (first) { armFlipped = want; flipSettling = false; flipLocked = false; flipBoost = false; }

  // A flip is starting: latch the azimuth that triggered it.
  if (!first && !flipLocked && want != armFlipped) {
    flipLocked = true;
    flipLockAz = az;
    flipLockSinceMs = millis();
  }

  float b, m, t;
  if (!first && want != armFlipped) {
    // Phase 1: stand the arm up and hold the base until it is vertical.
    m = M3_VERTICAL;
    t = CLAW_LEVEL_MODE ? M4_STRAIGHT : topForMiddle(M3_VERTICAL);
    b = servos[S_BASE].target;
    if (fabsf(servos[S_MIDDLE].current - M3_VERTICAL) < FLIP_VERTICAL_TOL_DEG) {
      armFlipped = want;
      flipSettling = true;
    }
  } else if (flipSettling) {
    // Phase 2: swing the base round while the arm stays vertical.
    b = baseForAzimuth(az, armFlipped);
    m = M3_VERTICAL;
    t = CLAW_LEVEL_MODE ? M4_STRAIGHT : topForMiddle(M3_VERTICAL);
    if (fabsf(servos[S_BASE].current - b) < FLIP_BASE_TOL_DEG) flipSettling = false;
  } else {
    // Phase 3 / normal: lean out to the requested elevation (y stays live).
    b = baseForAzimuth(az, armFlipped);
    m = middleForElevation(elev, armFlipped);
    t = topForArm(m, armFlipped, elev);
  }

  if (first) {
    servoAttach(servos[S_BASE], b);
    servoAttach(servos[S_MIDDLE], m);
    servoAttach(servos[S_TOP], t);
  }
  servoSetTarget(servos[S_BASE], b);
  servoSetTarget(servos[S_MIDDLE], m);
  servoSetTarget(servos[S_TOP], t);

  // Run the whole side flip (stand up, swing, lean out) at FLIP_RATE_DPS, and drop
  // back to the normal slew limits (and accept x again) once the arm has arrived.
  bool flipping = flipSettling || (!first && want != armFlipped);
  if (flipping) {
    flipBoost = true;
  } else if (flipBoost) {
    bool near = true;
    for (int id = S_BASE; id <= S_TOP; ++id)
      if (fabsf(servos[id].current - servos[id].target) > 2.0f) near = false;
    if (near) flipBoost = false;
  }
  if (!flipping && !flipBoost) flipLocked = false;
}

// =====================================================================
//                       RANGE-OF-MOTION TEST ('t')
// =====================================================================
// Walks the arm through the whole workspace so you can watch every wire and
// joint. Pattern (so the base only turns while the arm is standing vertical):
//   for each x:  y 90 -> 0 in yStep degrees -> back up to 90, then next x.
// The next y step is only sent once the servos have caught up with the last
// one, so every degree is really visited.
struct TestRun {
  bool active;
  bool paused;
  float xStep, yStep;
  uint32_t dwellMs, dwellUntilMs;
  float x, y;
  int phase;                 // 0 = at vertical, new x   1 = going down   2 = going up
  int line, lines;
  uint32_t startMs;
};
TestRun testRun = {};

bool armSettled() {
  for (int id = S_BASE; id <= S_TOP; ++id) {
    if (!servos[id].attached) return false;
    if (fabsf(servos[id].current - servos[id].target) > 0.5f) return false;
  }
  return !flipSettling;
}

void testStop(const char *why) {
  if (!testRun.active) return;
  testRun.active = false;
  testRun.paused = false;
  Serial.printf("# TEST %s (reached x %.0f, line %d of %d, %lu s). Arm is holding its last pose.\n",
                why, testRun.x, (testRun.line + 1 < testRun.lines ? testRun.line + 1 : testRun.lines),
                testRun.lines,
                (unsigned long)((millis() - testRun.startMs) / 1000));
}

void testStart(float xStep, float yStep, uint32_t dwellMs) {
  xStep = constrain(xStep, 1.0f, 360.0f);
  yStep = constrain(yStep, 1.0f, 90.0f);
  testRun = {};
  testRun.active = true;
  testRun.xStep = xStep;
  testRun.yStep = yStep;
  testRun.dwellMs = dwellMs;
  testRun.x = 0.0f;
  testRun.y = 90.0f;
  testRun.phase = 0;
  testRun.lines = (int)ceilf(360.0f / xStep);
  testRun.startMs = millis();
  int ySteps = (int)ceilf(90.0f / yStep);
  // about one servo tick (20 ms) per y step, plus the base swing and a little settling
  float perLine = 2.0f * ySteps * (0.02f + dwellMs / 1000.0f) + xStep / 90.0f + 0.3f;
  Serial.printf("# TEST start: x every %.0f deg (%d lines), y every %.0f deg, dwell %lu ms."
                " Estimated %.0f min.\n", xStep, testRun.lines, yStep, (unsigned long)dwellMs,
                testRun.lines * perLine / 60.0f);
  Serial.println("# The arm snaps to x 0, y 90 first. Keep hands and wires clear.");
  Serial.println("# p = pause/resume   s = stop   k = KILL (all limp)");
  cmdAz = 0.0f;
  cmdElev = 90.0f;
  cmdActive = true;
  applyArm(cmdAz, cmdElev);
}

void serviceTest() {
  if (!testRun.active || testRun.paused) return;
  if (runState != ST_WAITING && runState != ST_SAFE) { testStop("stopped (state changed)"); return; }
  cmdActive = true;
  if (!armSettled()) return;
  if ((int32_t)(millis() - testRun.dwellUntilMs) < 0) return;
  testRun.dwellUntilMs = millis() + testRun.dwellMs;

  switch (testRun.phase) {
    case 0:
      Serial.printf("# line %d of %d: x %.0f\n", testRun.line + 1, testRun.lines, testRun.x);
      testRun.phase = 1;
      break;
    case 1:
      if (testRun.y <= 0.0f) {
        Serial.printf("#   x %.0f y 0: base %.0f mid %.0f top %.0f\n", testRun.x,
                      servos[S_BASE].current, servos[S_MIDDLE].current, servos[S_TOP].current);
        testRun.phase = 2;
      } else {
        testRun.y = fmaxf(0.0f, testRun.y - testRun.yStep);
        cmdElev = testRun.y;
      }
      break;
    case 2:
      if (testRun.y >= 90.0f) {
        testRun.line++;
        testRun.x += testRun.xStep;
        if (testRun.x >= 360.0f) {
          cmdAz = 90.0f; cmdElev = 90.0f;
          testStop("complete");
          return;
        }
        cmdAz = testRun.x;
        cmdElev = 90.0f;
        testRun.phase = 0;
      } else {
        testRun.y = fminf(90.0f, testRun.y + testRun.yStep);
        cmdElev = testRun.y;
      }
      break;
  }
}

// =====================================================================
//                       CLAW RANGE TEST ('g')
// =====================================================================
// Sweeps the claw open -> closed -> open in steps so you can watch the jaws,
// see the servo angles, and tune the CLAW_* open/closed constants.
struct ClawTest {
  bool active;
  float frac, step;          // 0 = open, 1 = closed
  int dir;                   // +1 closing, -1 opening
  uint32_t dwellMs, dwellUntilMs;
};
ClawTest clawTest = {};

void clawTestSetFrac(float f) {
  servoSetTarget(servos[S_CLAW_STAR],
      CLAW_STAR_OPEN_DEG + (CLAW_STAR_CLOSED_DEG - CLAW_STAR_OPEN_DEG) * f);
  servoSetTarget(servos[S_CLAW_HEART],
      CLAW_HEART_OPEN_DEG + (CLAW_HEART_CLOSED_DEG - CLAW_HEART_OPEN_DEG) * f);
}

void clawTestStop(const char *why) {
  if (!clawTest.active) return;
  clawTest.active = false;
  releaseClaws();
  Serial.printf("# CLAW TEST %s (at %.0f%%). Claws released.\n", why, clawTest.frac * 100.0f);
}

void clawTestStart(float stepPct, uint32_t dwellMs) {
  clawTest = {};
  clawTest.active = true;
  clawTest.step = constrain(stepPct, 1.0f, 100.0f) / 100.0f;
  clawTest.dwellMs = dwellMs;
  clawTest.dir = 1;
  clawTest.frac = 0.0f;
  clawReleasePending = false;
  servoAttach(servos[S_CLAW_STAR],  CLAW_STAR_OPEN_DEG);
  servoAttach(servos[S_CLAW_HEART], CLAW_HEART_OPEN_DEG);
  clawTestSetFrac(0.0f);
  clawTest.dwellUntilMs = millis() + 800;
  Serial.printf("# CLAW TEST start: %.0f%% steps, dwell %lu ms. s = stop, k = KILL\n",
                clawTest.step * 100.0f, (unsigned long)dwellMs);
}

void serviceClawTest() {
  if (!clawTest.active) return;
  if (runState != ST_WAITING && runState != ST_SAFE) { clawTestStop("stopped (state changed)"); return; }
  clawReleasePending = false;
  for (int id = S_CLAW_STAR; id <= S_CLAW_HEART; ++id)
    if (servos[id].attached && fabsf(servos[id].current - servos[id].target) > 0.5f) return;
  if ((int32_t)(millis() - clawTest.dwellUntilMs) < 0) return;

  Serial.printf("#   claw %3.0f%%: star %.0f heart %.0f\n", clawTest.frac * 100.0f,
                servos[S_CLAW_STAR].current, servos[S_CLAW_HEART].current);

  bool atEnd = (clawTest.frac >= 1.0f || clawTest.frac <= 0.0f);
  if (clawTest.dir > 0 && clawTest.frac >= 1.0f) clawTest.dir = -1;
  else if (clawTest.dir < 0 && clawTest.frac <= 0.0f) { clawTestStop("complete"); return; }

  clawTest.frac = constrain(clawTest.frac + clawTest.dir * clawTest.step, 0.0f, 1.0f);
  clawTestSetFrac(clawTest.frac);
  clawTest.dwellUntilMs = millis() + (atEnd ? 1000 : clawTest.dwellMs);
}

// =====================================================================
//                    JOYSTICK BACKUP CONTROL ('j')
// =====================================================================
// X -> azimuth speed, Y -> elevation speed, stick press -> toggle claw.
// It just moves cmdAz / cmdElev, so the normal arm planner (including the
// 360 deg side-change logic) does the rest. Only active in WAITING or SAFE.
float joyNorm(int raw, float center) {
  float d = (float)raw - center;
  float span = (d >= 0.0f) ? (4095.0f - center) : center;
  if (span < 1.0f) return 0.0f;
  float n = constrain(d / span, -1.0f, 1.0f);
  if (fabsf(n) < JOY_DEADZONE) return 0.0f;
  float s = (fabsf(n) - JOY_DEADZONE) / (1.0f - JOY_DEADZONE);
  return n < 0.0f ? -s : s;
}

int joyReadAvg(uint8_t pin) {
  long sum = 0;
  for (int i = 0; i < 16; ++i) { sum += analogRead(pin); delayMicroseconds(200); }
  return (int)(sum / 16);
}

void joySetClaw(bool closed) {
  if (!ENABLE_CLAW) { Serial.println("# joystick claw ignored: ENABLE_CLAW is 0"); return; }
  clawReleasePending = false;
  servoAttach(servos[S_CLAW_STAR],  CLAW_STAR_OPEN_DEG);
  servoAttach(servos[S_CLAW_HEART], CLAW_HEART_OPEN_DEG);
  clawTestSetFrac(closed ? 1.0f : 0.0f);
  joyClawClosed = closed;
  joyClawSinceMs = millis();
  Serial.println(closed ? "# joystick: claw CLOSE" : "# joystick: claw OPEN");
}

void joySetEnabled(bool on) {
  joyEnabled = on;
  if (!on) { Serial.println("# joystick OFF"); return; }
  joyCenterX = joyReadAvg(JOY_X_PIN);
  joyCenterY = joyReadAvg(JOY_Y_PIN);
  joyClawClosed = false;
  joySwRaw = joySwStable = (digitalRead(JOY_SW_PIN) == LOW);
  Serial.printf("# joystick ON (WAITING/SAFE only). center x:%.0f y:%.0f (expect ~2048)\n",
                joyCenterX, joyCenterY);
  if (joyCenterX < 1200 || joyCenterX > 2900 || joyCenterY < 1200 || joyCenterY > 2900)
    Serial.println("# WARNING: stick center is far from mid-scale. Keep it centered, check wiring and 3.3V.");
}

void serviceJoystick(float dt) {
  if (!ENABLE_JOYSTICK || !joyEnabled) return;
  if ((runState != ST_WAITING && runState != ST_SAFE) || testRun.active || clawTest.active) return;

  uint32_t nowMs = millis();
  if (joyClawClosed && !servos[S_CLAW_STAR].attached) joyClawClosed = false;  // released elsewhere

  // Stick press (active low) toggles the claw.
  bool pressed = (digitalRead(JOY_SW_PIN) == LOW);
  if (pressed != joySwRaw) { joySwRaw = pressed; joySwChangeMs = nowMs; }
  if ((nowMs - joySwChangeMs) >= DEBOUNCE_MS && pressed != joySwStable) {
    joySwStable = pressed;
    if (pressed) joySetClaw(!joyClawClosed);
  }

  float jx = joyNorm(analogRead(JOY_X_PIN), joyCenterX) * JOY_X_INVERT;
  float jy = joyNorm(analogRead(JOY_Y_PIN), joyCenterY) * JOY_Y_INVERT;
  if (flipLocked) jx = 0.0f;          // x is ignored while the arm is flipping sides
  if (jx == 0.0f && jy == 0.0f) return;
  cmdAz   = wrap360(cmdAz + jx * JOY_AZ_RATE_DPS * dt);
  cmdElev = constrain(cmdElev + jy * JOY_ELEV_RATE_DPS * dt, 0.0f, 90.0f);
  cmdActive = true;   // serviceServos() applies it right after this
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

void enterSafe(const char *reason) {
  clawTestStop("stopped (safe mode)");
  testStop("stopped (safe mode)");
  runState = ST_SAFE;
  cmdActive = false;
  Serial.printf("# SAFE: %s.%s Press button or send 'c' to recalibrate.\n", reason,
                joyEnabled ? " Claw held (joystick on)." : " Claw releasing.");
  if (joyEnabled) {
    // The joystick is the backup controller: keep whatever the claw is holding.
    clawReleasePending = false;
    joyClawClosed = servos[S_CLAW_STAR].attached &&
        fabsf(servos[S_CLAW_STAR].current - CLAW_STAR_CLOSED_DEG) <
        fabsf(servos[S_CLAW_STAR].current - CLAW_STAR_OPEN_DEG);
    joyClawSinceMs = millis();
  } else {
    bool any = false;
    for (int id = S_CLAW_STAR; id <= S_CLAW_HEART; ++id) {
      if (servos[id].attached) {
        servoSetTarget(servos[id], id == S_CLAW_STAR ? CLAW_STAR_OPEN_DEG : CLAW_HEART_OPEN_DEG);
        any = true;
      }
    }
    clawReleasePending = any;
    clawReleaseDeadlineMs = millis() + CLAW_RELEASE_TIMEOUT_MS;
  }
  nextProbeMs = millis() + 1000;
}

void killAll() {
  joyEnabled = false;
  joyClawClosed = false;
  clawTestStop("stopped (kill)");
  testStop("stopped (kill)");
  releaseAllServos();
  cmdActive = false;
  flipLocked = false;
  flipBoost = false;
  runState = ST_SAFE;
  Serial.println("# KILL: all servos released (limp). Press button or send 'c' to restart.");
  nextProbeMs = millis() + 1000;
}

void beginCountdown() {
  clawTestStop("stopped (calibration)");
  testStop("stopped (calibration)");
  releaseClaws();
  cmdActive = false;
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
  calStartMs = millis();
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
  tiltAngles(imus[IDX_WRIST].orientation, zeroTiltRoll, zeroTiltPitch);
  accelX0 = imus[IDX_WRIST].raw[0] / ACCEL_LSB_PER_G;
  accelY0 = imus[IDX_WRIST].raw[1] / ACCEL_LSB_PER_G;
  accelXFilt = accelYFilt = 0.0f;
  digitZero = currentDigitRelative();
  outRoll = outPitch = outputGrip = 0.0f;
  outputInitialized = true;
}

// Capture the neutral pose after a short delay, so the hand has time to leave the
// button / keyboard and settle back into the neutral pose.
void requestRecenter() {
  recenterPending = true;
  recenterAtMs = millis() + RECENTER_DELAY_MS;
  Serial.printf("# re-centering in %.1f s: return to NEUTRAL and hold still\n",
                RECENTER_DELAY_MS / 1000.0f);
}

void startRunning() {
  runState = ST_RUNNING;
  recenterPending = false;
  cmdActive = false;
  armFlipped = false;
  flipSettling = false;
  flipBoost = false;
  flipLocked = false;
  if (ENABLE_CLAW) {
    servoAttach(servos[S_CLAW_STAR],  CLAW_STAR_OPEN_DEG);
    servoAttach(servos[S_CLAW_HEART], CLAW_HEART_OPEN_DEG);
  }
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
    if (m.calCount < CAL_MIN_SAMPLES) {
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
  Serial.printf("# cal ok: ~%lu Hz effective sample rate\n",
                (unsigned long)(imus[0].calCount * 1000UL / CALIBRATION_MS));
  captureZeroPose();
  startRunning();
}

// =====================================================================
//                        CALIBRATION SAMPLING
// =====================================================================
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

void calculateControlValues() {
  // Wrist roll / pitch from gravity, relative to the neutral pose captured at
  // calibration. Heading (yaw) is ignored: no drift, no yaw leaking into roll/pitch.
  float tiltRoll, tiltPitch;
  tiltAngles(imus[IDX_WRIST].orientation, tiltRoll, tiltPitch);
  float reqRoll  = constrain(wrap180(tiltRoll  - zeroTiltRoll)  * ROLL_INVERT,  -ROLL_LIMIT,  ROLL_LIMIT);
  float reqPitch = constrain(wrap180(tiltPitch - zeroTiltPitch) * PITCH_INVERT, -PITCH_LIMIT, PITCH_LIMIT);

  // Raw wrist accelerometer, relative to neutral and smoothed (accel x source).
  float axRel = (imus[IDX_WRIST].raw[0] / ACCEL_LSB_PER_G - accelX0) * ACCEL_X_INVERT;
  float ayRel = (imus[IDX_WRIST].raw[1] / ACCEL_LSB_PER_G - accelY0) * ACCEL_Y_INVERT;
  accelXFilt += ACCEL_EMA_ALPHA * (axRel - accelXFilt);
  accelYFilt += ACCEL_EMA_ALPHA * (ayRel - accelYFilt);

  Quaternion delta = qMultiply(qConjugate(digitZero), currentDigitRelative());
  normalizeQuaternion(delta);
  float relAngle;
  if (GRIP_AXIS >= 0) {
    float dRoll, dPitch, dYaw;
    quaternionToEuler(delta, dRoll, dPitch, dYaw);
    float axisAngles[3] = { dRoll, dPitch, dYaw };
    relAngle = fabsf(wrap180(axisAngles[GRIP_AXIS]));
  } else {
    float scalar = constrain(fabsf(delta.w), 0.0f, 1.0f);
    relAngle = 2.0f * acosf(scalar) * RAD_TO_DEG_F;
  }
  float span = GRIP_CLOSED_DEG - GRIP_OPEN_DEG;
  float grip = span > 0.0f ? (relAngle - GRIP_OPEN_DEG) / span : 0.0f;
  grip = constrain(grip, 0.0f, 1.0f);
  if (GRIP_INVERT) grip = 1.0f - grip;

  if (!outputInitialized) {
    outRoll = reqRoll;
    outPitch = reqPitch;
    outputGrip = grip;
    outputInitialized = true;
  } else {
    outRoll  = deadzonedEma(reqRoll,  outRoll,  DEADZONE_DEG);
    outPitch = deadzonedEma(reqPitch, outPitch, DEADZONE_DEG);
    outputGrip = constrain(deadzonedEma(grip, outputGrip, DEADZONE_GRIP), 0.0f, 1.0f);
  }
}

void updateServoTargets(float dt) {
  if (ENABLE_CLAW) {
    float frac = outputGrip * GRIP_MAX_CLOSE;
    servoSetTarget(servos[S_CLAW_STAR],
                   CLAW_STAR_OPEN_DEG + (CLAW_STAR_CLOSED_DEG - CLAW_STAR_OPEN_DEG) * frac);
    servoSetTarget(servos[S_CLAW_HEART],
                   CLAW_HEART_OPEN_DEG + (CLAW_HEART_CLOSED_DEG - CLAW_HEART_OPEN_DEG) * frac);
  }

  float az, elev;
  if (xSourceAccel) {
    // Straight accelerometer X: -X / +X (relative to neutral) swing the arm either way.
    float ax = fabsf(accelXFilt) < ACCEL_DEADZONE_G ? 0.0f : accelXFilt;
    ax = constrain(ax, -ACCEL_X_RANGE_G, ACCEL_X_RANGE_G);
    az = AZ_CENTER_DEG + (ax / ACCEL_X_RANGE_G) * 180.0f;
    if (ACCEL_MODE_Y_FROM_ACCEL) {
      float ay = fabsf(accelYFilt) < ACCEL_DEADZONE_G ? 0.0f : accelYFilt;
      elev = mapFloat(ay, -ACCEL_Y_RANGE_G, ACCEL_Y_RANGE_G, 0.0f, 90.0f);
    } else {
      elev = mapFloat(outPitch, -PITCH_RANGE_DEG, PITCH_RANGE_DEG, 0.0f, 90.0f);
    }
  } else {
    az = AZ_CENTER_DEG + AZ_GAIN * outRoll;
    elev = mapFloat(outPitch, -PITCH_RANGE_DEG, PITCH_RANGE_DEG, 0.0f, 90.0f);
  }
  applyArm(az, elev);
}

void serviceServos() {
  uint32_t now = micros();
  float dt = (now - previousServoUs) * 1.0e-6f;
  previousServoUs = now;
  if (dt > 0.1f) dt = 0.1f;

  serviceTest();
  serviceClawTest();
  serviceJoystick(dt);
  if (runState == ST_RUNNING) updateServoTargets(dt);
  else if (cmdActive) applyArm(cmdAz, cmdElev);

  float rateCap = (millis() < rampUntilMs) ? STARTUP_RATE_DPS : 1.0e6f;
  for (int i = 0; i < NUM_SERVOS; ++i)
    servoUpdate(servos[i], dt, rateCap, (flipBoost && i >= S_BASE) ? FLIP_RATE_DPS : 0.0f);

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
  Serial.println("# Commands: c=calibrate  z=re-center  b=arm vertical  r=read servos  k=KILL  h=help");
  Serial.println("#   x <deg> = azimuth 0..360   y <deg> = elevation 0..90 (90 up, 0 flat)");
  Serial.println("#   example: x 270 y 45 + Enter   (x / y / b / m: WAITING or SAFE only)");
  Serial.println("#   m <0-4> <deg> + Enter: jog raw servo (0 star 1 heart 2 base 3 mid 4 top)");
  Serial.println("#   t [xStep [yStep [dwellMs]]] = range test, every x, y 90->0->90 (p pause, s stop)");
  Serial.println("#   g [stepPct [dwellMs]] = claw range test (open->closed->open, s stop)");
  Serial.println("#   j = toggle joystick backup (X az speed, Y elev speed, press = claw)");
  Serial.println("#   a = toggle x source: wrist roll <-> raw accelerometer X");
  Serial.println("#   i=scan I2C buses  q=link test");
  Serial.println("# Button: short=calibrate / re-center, long=force calibrate");
}

void printServoReadout() {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    const SlewServo &s = servos[i];
    Serial.printf("# [%d] %-10s att:%d cur:%.1f deg (%d us) tgt:%.1f deg [%.0f..%.0f]\n",
                  i, s.name, s.attached ? 1 : 0,
                  s.current, (int)lroundf(degToUs(s.current)),
                  s.target, s.minDeg, s.maxDeg);
  }
  if (ENABLE_JOYSTICK)
    Serial.printf("# joystick %s raw x:%d y:%d sw:%d center %.0f/%.0f\n", joyEnabled ? "ON" : "off",
                  analogRead(JOY_X_PIN), analogRead(JOY_Y_PIN), digitalRead(JOY_SW_PIN),
                  joyCenterX, joyCenterY);
}

void printArmPlan() {
  Serial.printf("# arm: az %.0f elev %.0f -> base %.0f mid %.0f top %.0f (side %s%s)\n",
                curAz, curElev, servos[S_BASE].target, servos[S_MIDDLE].target,
                servos[S_TOP].target, armFlipped ? "flipped" : "normal",
                flipLocked ? ", swapping sides (x locked)" : "");
}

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

void linkTest() {
  for (int i = 0; i < NUM_IMU; ++i) {
    uint32_t t0 = millis();
    int good = 0;
    for (int k = 0; k < 200; ++k) {
      if (readImu(imus[i])) ++good;
      delayMicroseconds(1000);
    }
    Serial.printf("# link %s: %d of 200 reads ok in %lu ms\n",
                  imus[i].name, good, (unsigned long)(millis() - t0));
  }
}

void handleJog(const char *args) {
  if (testRun.active) { Serial.println("# range test running: send s to stop first"); return; }
  if (clawTest.active) { Serial.println("# claw test running: send s to stop first"); return; }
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
  if ((idx == S_CLAW_STAR || idx == S_CLAW_HEART) && !ENABLE_CLAW)
    Serial.println("# note: ENABLE_CLAW is 0, but this jog is manual so it is allowed");
  SlewServo &s = servos[idx];
  float clamped = constrain(deg, s.minDeg, s.maxDeg);
  if (clamped != deg)
    Serial.printf("# %s limited to [%.0f, %.0f]\n", s.name, s.minDeg, s.maxDeg);
  if (idx <= S_CLAW_HEART) clawReleasePending = false;
  else cmdActive = false;            // a manual jog takes over from x / y
  if (!s.attached) servoAttach(s, clamped);
  servoSetTarget(s, clamped);
  Serial.printf("# jog %s -> %.0f deg\n", s.name, clamped);
}

void handleAxisLine(const char *line) {
  if (testRun.active) { Serial.println("# range test running: send s to stop first"); return; }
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
      Serial.println("# usage: x <deg 0..360>  y <deg 0..90>   (e.g. x 270 y 45)");
      return;
    }
    p = end;
    any = true;
    if (c == 'x') cmdAz = wrap360(v);
    else          cmdElev = constrain(v, 0.0f, 90.0f);
  }
  if (!any) {
    Serial.println("# usage: x <deg 0..360>  y <deg 0..90>   (e.g. x 270 y 45)");
    return;
  }
  cmdActive = true;
  applyArm(cmdAz, cmdElev);
  printArmPlan();
}

void handleTestLine(const char *args) {
  if (runState != ST_WAITING && runState != ST_SAFE) {
    Serial.println("# t only works in WAITING or SAFE");
    return;
  }
  if (testRun.active) { Serial.println("# range test already running (s = stop)"); return; }
  if (clawTest.active) { Serial.println("# claw test running: send s to stop first"); return; }
  float xs = 1.0f, ys = 1.0f;
  unsigned long dwell = 0;
  int n = sscanf(args, "%f %f %lu", &xs, &ys, &dwell);
  if (n < 0) n = 0;          // no arguments = defaults (every degree)
  testStart(xs, ys, (uint32_t)dwell);
}

void handleClawTestLine(const char *args) {
  if (runState != ST_WAITING && runState != ST_SAFE) {
    Serial.println("# g only works in WAITING or SAFE");
    return;
  }
  if (testRun.active) { Serial.println("# range test running: send s first"); return; }
  if (clawTest.active) { Serial.println("# claw test already running (s = stop)"); return; }
  float step = 10.0f;
  unsigned long dwell = 400;
  sscanf(args, "%f %lu", &step, &dwell);
  clawTestStart(step, (uint32_t)dwell);
}

void handleLine(const char *line) {
  if (line[0] == 'm') handleJog(line + 1);
  else if (line[0] == 't') handleTestLine(line + 1);
  else if (line[0] == 'g') handleClawTestLine(line + 1);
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
      case 'z': if (runState == ST_RUNNING && faultMask == 0) requestRecenter(); break;
      case 'r': printServoReadout(); break;
      case 'b':
        if (runState == ST_WAITING || runState == ST_SAFE) {
          testStop("stopped (base position)");
          cmdAz = 90.0f; cmdElev = 90.0f; cmdActive = true;
          applyArm(cmdAz, cmdElev);
          printArmPlan();
        } else Serial.println("# b only works in WAITING or SAFE");
        break;
      case 'k':
      case '!': killAll(); break;
      case 'p':
        if (testRun.active) {
          testRun.paused = !testRun.paused;
          Serial.println(testRun.paused ? "# test paused (arm holds)" : "# test resumed");
        }
        break;
      case 's': testStop("stopped by user"); clawTestStop("stopped by user"); break;
      case 'm':
      case 'x':
      case 'y':
      case 'g':
      case 't': lineMode = true; buf[0] = ch; len = 1; break;
      case 'i': if (runState == ST_WAITING || runState == ST_SAFE) scanBuses(); break;
      case 'q': if (runState == ST_WAITING || runState == ST_SAFE) linkTest(); break;
      case 'j': if (ENABLE_JOYSTICK) joySetEnabled(!joyEnabled); break;
      case 'a':
        xSourceAccel = !xSourceAccel;
        accelXFilt = accelYFilt = 0.0f;
        Serial.printf("# x source: %s\n", xSourceAccel
            ? "ACCEL (raw wrist accelerometer X for azimuth, Y for elevation)"
            : "ROLL (gravity-referenced wrist roll for azimuth, pitch for elevation)");
        break;
      case 'h': printHelp(); break;
      default: break;
    }
  }
}

void onShortPress() {
  switch (runState) {
    case ST_RUNNING:
      if (faultMask == 0) requestRecenter();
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
  char line[240];
  unsigned long sps = (unsigned long)sampleCount * STATUS_HZ;   // IMU samples per second
  sampleCount = 0;
  int length = snprintf(line, sizeof(line),
      "RUN %s roll:%.1f pitch:%.1f ax:%.2f ay:%.2f G:%.2f | az:%.0f el:%.0f %s | base:%.0f mid:%.0f top:%.0f"
      " | fault:%u | sps:%lu i2c:%lu\n",
      xSourceAccel ? "ACCEL" : "ROLL", outRoll, outPitch, accelXFilt, accelYFilt, outputGrip, curAz, curElev,
      flipLocked ? "SWAP" : (armFlipped ? "flip" : "norm"),
      servos[S_BASE].current, servos[S_MIDDLE].current, servos[S_TOP].current,
      (unsigned)faultMask, sps, (unsigned long)i2cRecoveries);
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
    if (dt > 0.1f) dt = 0.1f;
  }
  previousSampleUs = sampleTime;

  faultMask = 0;
  bool moved = false;
  const Imu *movedBy = nullptr;
  bool ok[NUM_IMU];
#if PROFILE_READS
  static uint32_t readUsWorst[NUM_IMU] = {0, 0, 0};
  static uint32_t lastRptMs = 0;
#endif
  for (int i = 0; i < NUM_IMU; ++i) {
#if PROFILE_READS
    uint32_t t0 = micros();
#endif
    ok[i] = updateImu(imus[i], nowMs);
#if PROFILE_READS
    uint32_t d = micros() - t0;
    if (d > readUsWorst[i]) readUsWorst[i] = d;
#endif
    if ((uint32_t)(nowMs - imus[i].lastGoodMs) > FAULT_TIMEOUT_MS)
      faultMask |= (uint8_t)(1U << i);
  }
#if PROFILE_READS
  if ((uint32_t)(nowMs - lastRptMs) > 1000) {
    lastRptMs = nowMs;
    Serial.printf("# worst read us: thumb %lu pinkie %lu wrist %lu\n",
                  (unsigned long)readUsWorst[0], (unsigned long)readUsWorst[1],
                  (unsigned long)readUsWorst[2]);
    memset(readUsWorst, 0, sizeof(readUsWorst));
  }
#endif
  if (faultMask != 0) {
    enterSafe("sensor fault");
    return;
  }

  for (int i = 0; i < NUM_IMU; ++i) {
    if (!ok[i]) continue;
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
      if ((uint32_t)(nowMs - calStartMs) > CAL_TIMEOUT_MS) {
        enterSafe("calibration timed out, glove could not be held still");
        return;
      }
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
    calculateControlValues();
    ++sampleCount;
    if (recenterPending && (int32_t)(nowMs - recenterAtMs) >= 0) {
      recenterPending = false;
      captureZeroPose();
      Serial.println("# re-centered");
    }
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
            CLAW_STAR_OPEN_DEG, CLAW_STAR_CLOSED_DEG, CLAW_RATE_DPS);
  initServo(servos[S_CLAW_HEART], "claw_heart", SERVO_CLAW_HEART_PIN,
            CLAW_HEART_OPEN_DEG, CLAW_HEART_CLOSED_DEG, CLAW_RATE_DPS);
  initServo(servos[S_BASE],   "base",   SERVO_BASE_PIN,   BASE_SERVO_MIN,   BASE_SERVO_MAX,   BASE_RATE_DPS);
  initServo(servos[S_MIDDLE], "middle", SERVO_MIDDLE_PIN, MIDDLE_SERVO_MIN, MIDDLE_SERVO_MAX, ARM_RATE_DPS);
  initServo(servos[S_TOP],    "top",    SERVO_TOP_PIN,    TOP_SERVO_MIN,    TOP_SERVO_MAX,    ARM_RATE_DPS);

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
    buttonIdleLevel = digitalRead(BUTTON_PIN);
  }
  if (STATUS_LED_PIN >= 0) pinMode(STATUS_LED_PIN, OUTPUT);
  if (ENABLE_JOYSTICK) {
    analogSetPinAttenuation(JOY_X_PIN, ADC_11db);   // full 0..3.3 V range
    analogSetPinAttenuation(JOY_Y_PIN, ADC_11db);
    pinMode(JOY_SW_PIN, INPUT_PULLUP);
  }

  runState = ST_WAITING;
  nextServoUs = micros();
  previousServoUs = micros();
  nextProbeMs = millis() + 500;
  Serial.println("# Servos are LIMP until you command them.");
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
