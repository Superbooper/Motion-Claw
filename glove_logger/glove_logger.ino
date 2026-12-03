/*
 * ESP32 glove controller: 3 MPU6050 sensors, 5 hobby servos.
 * Bus A: thumb 0x68 + pinkie 0x69 on Wire, SDA 21 / SCL 22.
 * Bus B: wrist 0x68 on Wire1, SDA 19 / SCL 26.
 *
 * No servo attaches at boot. Sensor warmup, calibration, diagnostics, and
 * simulated target calculation work with the default invalid servo settings.
 * Physical output requires measured settings and verification flags below,
 * successful calibration, ZERO, and the explicit ARM command.
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>
#include <string.h>
#include <stdarg.h>
#include <esp_system.h>

// =========================== USER CONFIGURATION ===========================
// Wiring and fixed sensor setup. These values preserve the existing hardware.
constexpr uint8_t SDA_A = 21;                 // Keep this pin for thumb and pinkie data.
constexpr uint8_t SCL_A = 22;                  // Keep this pin for thumb and pinkie clock.
constexpr uint8_t SDA_B = 19;                 // Keep this pin for wrist data on Wire1.
constexpr uint8_t SCL_B = 26;                  // Keep this pin for wrist clock on Wire1.
constexpr uint8_t THUMB_ADDRESS = 0x68;         // Use the thumb sensor's existing I2C address.
constexpr uint8_t PINKIE_ADDRESS = 0x69;        // Use the pinkie sensor's existing I2C address.
constexpr uint8_t WRIST_ADDRESS = 0x68;         // Use the wrist sensor's existing I2C address.
constexpr uint32_t I2C_FREQ = 400000;           // Preserve the existing 400 kHz bus speed.
constexpr uint16_t I2C_TIMEOUT_MS = 5;          // Stop a blocked sensor transaction after 5 ms.
constexpr uint32_t SERIAL_BAUD = 921600;        // Set the USB serial connection speed.
constexpr uint8_t ACCEL_RANGE_REG = 0x08;     // Keep the MPU6050 accelerometer at plus or minus 4 g.
constexpr uint8_t GYRO_RANGE_REG = 0x08;      // Keep the MPU6050 gyroscope at plus or minus 500 degrees per second.
constexpr uint8_t DLPF_CFG = 0x03;            // Keep the MPU6050 digital low-pass filter at 44 Hz.
constexpr uint16_t SAMPLE_HZ = 200;             // Run sensor fusion 200 times per second.
constexpr uint8_t SERVO_HZ = 50;                // Send hobby servo pulses at 50 Hz.
constexpr uint8_t STATUS_HZ = 10;               // Print diagnostics ten times per second.

// TODO: USER CONFIGURATION — choose warmup from measured sensor temperature
// stabilization; log temperature during WARMUP and increase this if it drifts.
constexpr uint32_t IMU_WARMUP_MS = 15000;       // Wait this long for sensor temperatures to settle.
// TODO: USER CONFIGURATION — select after observing sensor noise while still.
// Gyro max must be below the slowest intentional movement you need to reject.
constexpr float STILL_GYRO_MAX_DPS = 1.5f;      // Reject a still sample if gyro magnitude is higher.
// TODO: USER CONFIGURATION — set from stationary gyro-noise measurements.
constexpr float STILL_GYRO_VARIANCE_MAX_DPS2 = 0.04f; // Reject excess gyro variation in the still window.
// TODO: USER CONFIGURATION — set from stationary accel-noise measurements.
constexpr float STILL_ACCEL_VARIANCE_MAX_G2 = 0.0025f; // Reject excess accelerometer variation in the still window.
// TODO: USER CONFIGURATION — adjust only from measured resting acceleration.
constexpr float STILL_ACCEL_MIN_G = 0.85f;       // Accept a still reading only above this gravity magnitude.
constexpr float STILL_ACCEL_MAX_G = 1.15f;       // TODO: USER CONFIGURATION — set the upper resting gravity bound from IMU logs.
constexpr uint8_t STILL_WINDOW_SAMPLES = 40;     // TODO: USER CONFIGURATION — choose how many samples define a still window.
// TODO: USER CONFIGURATION — choose the required continuous stationary span.
constexpr uint16_t CALIBRATION_REQUIRED_SAMPLES = 600; // Require this many consecutive still samples for bias calibration.
// TODO: USER CONFIGURATION — keep enough time for the operator to settle.
constexpr uint32_t CALIBRATION_PREP_MS = 5000;   // Give the user this much time to settle before sampling.
// TODO: USER CONFIGURATION — allow time for the user to hold the glove still.
constexpr uint32_t CALIBRATION_TIMEOUT_MS = 45000; // Stop calibration if enough still samples are not collected by then.
constexpr uint32_t WARMUP_LOG_PERIOD_MS = 1000;   // Print warmup status at this interval.
constexpr uint32_t CALIBRATION_LOG_PERIOD_MS = 1000; // Print calibration progress at this interval.

// Filter and controller sensitivity. These do not describe mechanical limits.
constexpr float AHRS_KP = 2.0f;                 // Set how strongly gravity corrects the orientation filter.
constexpr float ACCEL_TRUST_FULL_G_ERROR = 0.08f; // Trust acceleration fully within this 1 g error.
constexpr float ACCEL_TRUST_ZERO_G_ERROR = 0.25f; // Ignore gravity correction beyond this 1 g error.
constexpr float EMA_ALPHA = 0.22f;               // Set the output smoothing amount; larger values react faster.
constexpr float ANGLE_DEADZONE_DEG = 0.45f;      // Ignore wrist changes smaller than this angle.
constexpr float GRIP_DEADZONE = 0.012f;          // Ignore normalized grip changes smaller than this value.
constexpr float GRIP_NEUTRAL_TOLERANCE_DEG = 1.0f; // Treat this much relative finger rotation as the captured open pose.
constexpr float ARM_NEUTRAL_TOLERANCE_DEG = 5.0f; // Require wrist axes to stay within this angle before ARM.
// TODO: USER CONFIGURATION — enter the signed bend-axis readings for the open
// and closed poses after ZERO; use -1 sentinels until the bend axis is measured.
constexpr float GRIP_OPEN_RELATIVE_DEG = -1.0f;  // TODO: USER CONFIGURATION - enter the signed relative angle measured with fingers open; -1 blocks arming.
constexpr float GRIP_CLOSED_RELATIVE_DEG = -1.0f; // TODO: USER CONFIGURATION - enter the signed relative angle at a comfortable close; it must exceed open.
constexpr float GRIP_BEND_AXIS[3] = {0,0,0};    // TODO: USER CONFIGURATION - enter a measured unit vector along finger flex; zero keeps grip mapping disabled.
constexpr bool GRIP_INVERT = false;              // Set true only when measured finger flex has the opposite sign to the configured bend axis.
constexpr bool VERIFY_GRIP_MAPPING = false; // TODO: USER CONFIGURATION — enable only after verifying bend axis and thresholds unloaded.
// Bias tracking is DISARMED-only. Set conservatively from observed warm drift.
constexpr float DISARMED_BIAS_TRACK_ALPHA = 0.0005f; // Set how quickly still sensors adapt gyro bias while disarmed.
constexpr float EULER_SINGULARITY_LIMIT_DEG = 85.0f; // Stop wrist control near this Euler pitch singularity.
// This is a total close-and-hold budget: it must include rate-limited closure,
// command angle rounding, one 50 Hz update, and millis() timing precision.
// A longer interval gives more demonstration hold time but leaves claw torque
// on longer; expiry detaches both claws and may drop an object. This is not
// force, current, stall, or object-presence detection.
// TODO: USER CONFIGURATION — this is the full close-and-hold time budget.
// It must allow rate-limited closure plus command rounding and the 50 Hz update.
// A longer budget permits a longer hold, but leaves motor torque on longer.
// Timeout detaches claw PWM; this can drop an object and is not force sensing.
constexpr uint32_t CLAW_CLOSE_TIMEOUT_MS = 700; // TODO: USER CONFIGURATION - choose total close-and-hold time after measuring demo needs and configured closure rates.
constexpr float CLAW_OPEN_RESET_PROGRESS = 0.03f; // Reset timeout only when target and actual claws are both within this fraction of open travel.

// TODO: USER CONFIGURATION — adjust after DIAG shows the useful wrist travel.
// Values are anatomical roll(X), pitch(Y), yaw(Z) input limits in degrees.
constexpr float WRIST_X_INPUT_MIN_DEG = -60.0f;  // TODO: USER CONFIGURATION — measured negative wrist roll limit.
constexpr float WRIST_X_INPUT_MAX_DEG = 60.0f;   // TODO: USER CONFIGURATION — measured positive wrist roll limit.
constexpr float WRIST_Y_INPUT_MIN_DEG = -45.0f;  // TODO: USER CONFIGURATION — measured negative wrist pitch limit.
constexpr float WRIST_Y_INPUT_MAX_DEG = 45.0f;   // TODO: USER CONFIGURATION — measured positive wrist pitch limit.
constexpr float WRIST_Z_INPUT_MIN_DEG = -60.0f;  // TODO: USER CONFIGURATION — measured negative wrist yaw limit.
constexpr float WRIST_Z_INPUT_MAX_DEG = 60.0f;   // TODO: USER CONFIGURATION — measured positive wrist yaw limit.
// TODO: USER CONFIGURATION — replace each -1 with a measured target servo
// angle at that input endpoint. Swapping the pair reverses that servo direction.
constexpr float BASE_OUT_AT_INPUT_MIN_DEG = -1.0f; // TODO: USER CONFIGURATION — safe base-servo angle at minimum wrist roll.
constexpr float BASE_OUT_AT_INPUT_MAX_DEG = -1.0f; // TODO: USER CONFIGURATION — safe base-servo angle at maximum wrist roll.
constexpr float MIDDLE_OUT_AT_INPUT_MIN_DEG = -1.0f; // TODO: USER CONFIGURATION — safe middle-servo angle at minimum wrist pitch.
constexpr float MIDDLE_OUT_AT_INPUT_MAX_DEG = -1.0f; // TODO: USER CONFIGURATION — safe middle-servo angle at maximum wrist pitch.
constexpr float TOP_OUT_AT_INPUT_MIN_DEG = -1.0f; // TODO: USER CONFIGURATION — safe top-servo angle at minimum wrist yaw.
constexpr float TOP_OUT_AT_INPUT_MAX_DEG = -1.0f; // TODO: USER CONFIGURATION — safe top-servo angle at maximum wrist yaw.
// Axis selections are independent of sensor mounting transforms. This project
// requested wrist anatomical X/roll -> base; middle and top remain distinct.
enum WristAxis : uint8_t { WRIST_X = 0, WRIST_Y = 1, WRIST_Z = 2 }; // Name the wrist axes used by servo mappings.
constexpr WristAxis BASE_CONTROL_AXIS = WRIST_X; // Use wrist roll to command the base servo.
constexpr WristAxis MIDDLE_CONTROL_AXIS = WRIST_Y; // Use wrist pitch to command the middle servo.
constexpr WristAxis TOP_CONTROL_AXIS = WRIST_Z;  // Use wrist yaw to command the top servo.
// TODO: USER CONFIGURATION — set only ±1 after unloaded direction checks.
constexpr float BASE_DIRECTION = 1.0f;   // TODO: USER CONFIGURATION — use +1 or -1 after checking base direction unloaded.
constexpr float MIDDLE_DIRECTION = 1.0f; // TODO: USER CONFIGURATION — use +1 or -1 after checking middle direction unloaded.
constexpr float TOP_DIRECTION = 1.0f;    // TODO: USER CONFIGURATION — use +1 or -1 after checking top direction unloaded.
constexpr bool VERIFY_SERVO_DIRECTIONS = false; // TODO: USER CONFIGURATION — confirm unloaded direction
// TODO: USER CONFIGURATION — step size for unloaded, one-servo-at-a-time test.
constexpr float MANUAL_TEST_STEP_DEG = 1.0f; // Set the small angle change for each manual TEST step.

// Five exact servo outputs. All angles below are intentionally invalid until
// physically measured. Never replace a sentinel with a guess to enable ARM.
constexpr uint8_t SERVO_CLAW_STAR_PIN = 18;       // Keep the star claw servo signal on GPIO 18.
constexpr uint8_t SERVO_CLAW_HEART_PIN = 23;      // Keep the heart claw servo signal on GPIO 23.
constexpr uint8_t SERVO_BASE_PIN = 27;            // Keep the base servo signal on GPIO 27.
constexpr uint8_t SERVO_MIDDLE_PIN = 33;          // Keep the middle servo signal on GPIO 33.
constexpr uint8_t SERVO_TOP_PIN = 32;             // Keep the top servo signal on GPIO 32.
constexpr int SERVO_ATTACH_NOMINAL_US = 1500; // TODO: USER CONFIGURATION — verify the library's first pulse on this build.
constexpr float ATTACH_ANGLE_TOLERANCE_DEG = 0.5f; // Require measured startup angle to match the initial pulse this closely.

struct ServoUserConfig {
  const char *name;       // Human-readable servo name used in diagnostics.
  uint8_t pin;            // Fixed output pin listed in this USER CONFIGURATION section.
  float safeMinDeg;        // TODO: USER CONFIGURATION - measure the lowest angle with free motion and no collision.
  float safeMaxDeg;        // TODO: USER CONFIGURATION - measure the highest angle with free motion and no collision.
  float neutralDeg;        // TODO: USER CONFIGURATION - measure the mechanism's intended neutral angle.
  float startupDeg;        // TODO: USER CONFIGURATION - measure servo angle before attach and match the first pulse position.
  float maxRateDegPerSec;  // TODO: USER CONFIGURATION - set a gradual rate verified on the unloaded mechanism, then recheck loaded.
  int pulseMinUs;          // TODO: USER CONFIGURATION - use the exact servo datasheet minimum and confirm on a bench without linkage.
  int pulseMaxUs;          // TODO: USER CONFIGURATION - use the exact servo datasheet maximum and confirm on a bench without linkage.
  float testMinDeg;        // TODO: USER CONFIGURATION - set a narrow manual-test minimum with the linkage removed.
  float testMaxDeg;        // TODO: USER CONFIGURATION - set a narrow manual-test maximum with the linkage removed.
  float clawOpenDeg;       // TODO: USER CONFIGURATION - for each claw, measure the open angle where the linkage moves freely.
  float clawClosedDeg;     // TODO: USER CONFIGURATION - for each claw, measure the last angle before the pincers collide.
};

// TODO: USER CONFIGURATION - each row below has twelve -1 placeholders, in this
// order: safe minimum, safe maximum, neutral, physical startup, max slew rate,
// minimum pulse, maximum pulse, manual-test minimum, manual-test maximum,
// claw open, and claw closed. Measure travel with support and low speed; match
// startup to the physical position before attach; verify pulse limits against
// the exact servo datasheet and bench setup; test bounds require linkage removal.
// Slew rates constrain commands only; they do not detect force or a stalled motor.
ServoUserConfig SERVO_CONFIG[5] = {
  {"servo_claw_star",  SERVO_CLAW_STAR_PIN,  -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}, // Replace each sentinel with measured values above.
  {"servo_claw_heart", SERVO_CLAW_HEART_PIN, -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}, // Replace each sentinel with measured values above.
  {"servo_base",       SERVO_BASE_PIN,       -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}, // Replace each sentinel with measured values above.
  {"servo_middle",     SERVO_MIDDLE_PIN,     -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}, // Replace each sentinel with measured values above.
  {"servo_top",        SERVO_TOP_PIN,        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}  // Replace each sentinel with measured values above.
};
// TODO: USER CONFIGURATION — set true only after the corresponding physical
// measurements and checks have been completed. Defaults intentionally inhibit
// both ARM and TEST; TEST also requires its servo to be mechanically unloaded.
constexpr bool VERIFY_SERVO_LIMITS = false; // TODO: USER CONFIGURATION — enable only after each full travel limit is checked.
constexpr bool VERIFY_SERVO_PULSE_RANGES = false; // TODO: USER CONFIGURATION — enable only after datasheet and bench checks.
constexpr bool VERIFY_NEUTRAL_AND_START_POSITIONS = false; // TODO: USER CONFIGURATION — enable after physical position measurements.
constexpr bool VERIFY_1500US_ATTACH_POSITION = false; // TODO: USER CONFIGURATION — enable after first-pulse positions are verified.
constexpr bool VERIFY_CLAW_CLEARANCE_TRAJECTORY = false; // TODO: USER CONFIGURATION — enable after checking the paired path.
constexpr bool VERIFY_SENSOR_MOUNT_TRANSFORMS = false; // TODO: USER CONFIGURATION — enable after independent axis diagnostics.
constexpr bool VERIFY_TEST_SERVO_UNLOADED = false; // TODO: USER CONFIGURATION — enable only with that servo's linkage removed.

// TODO: USER CONFIGURATION — replace zero invalid sentinels after DIAG: separately
// move each wrist axis and compare raw vs transformed vectors. The signed axis
// map must be a proper rotation (determinant +1); quaternion is applied after it.
// Do not guess wrist orientation from the package/PCB description.
struct Quaternion { float w,x,y,z; }; // Store orientation as scalar w and vector x, y, z components.
const int8_t SENSOR_AXIS_MAP[3][3][3] = {
  {{0,0,0},{0,0,0},{0,0,0}}, // TODO: USER CONFIGURATION — enter thumb's measured right-handed axis swaps and signs.
  {{0,0,0},{0,0,0},{0,0,0}}, // TODO: USER CONFIGURATION — enter pinkie's measured right-handed axis swaps and signs.
  {{0,0,0},{0,0,0},{0,0,0}}  // TODO: USER CONFIGURATION — enter wrist's measured right-handed axis swaps and signs.
};
const Quaternion SENSOR_MOUNT_ROTATION[3] = {
  {0,0,0,0}, // TODO: USER CONFIGURATION — enter the measured thumb mount quaternion; zero is invalid.
  {0,0,0,0}, // TODO: USER CONFIGURATION — enter the measured pinkie mount quaternion; zero is invalid.
  {0,0,0,0}  // TODO: USER CONFIGURATION — enter the measured wrist mount quaternion; zero is invalid.
};
// ========================================================================

#define NUM_IMU 3
#define IDX_THUMB 0
#define IDX_PINKIE 1
#define IDX_WRIST 2
#define ACCEL_LSB_PER_G (16384.0f / (1 << (ACCEL_RANGE_REG >> 3)))
#define GYRO_LSB_PER_DPS (131.0f / (1 << (GYRO_RANGE_REG >> 3)))

constexpr uint32_t SAMPLE_PERIOD_US=1000000UL/SAMPLE_HZ;
constexpr uint32_t SERVO_PERIOD_US=1000000UL/SERVO_HZ;
constexpr uint32_t STATUS_PERIOD_US=1000000UL/STATUS_HZ;
constexpr float DEG_TO_RAD_F=0.017453292519943295f;
constexpr float RAD_TO_DEG_F=57.29577951308232f;
constexpr float INVALID_DEG=-1.0f;

struct Imu {
  TwoWire *bus; uint8_t addr; const char *name;
  int16_t raw[7]; // ax ay az temp gx gy gz, last successful burst
  float accelG[3], gyroDps[3], temperatureC;
  float gyroBias[3]; double gyroBiasSum[3], accelSum[3];
  uint32_t calibrationCount; bool readOk;
  Quaternion orientation, trackingReference, neutralPose;
};
Imu imus[NUM_IMU] = {
  {&Wire,THUMB_ADDRESS,"thumb",{0},{0},{0},0,{0},{0},{0},0,false,{1,0,0,0},{1,0,0,0},{1,0,0,0}},
  {&Wire,PINKIE_ADDRESS,"pinkie",{0},{0},{0},0,{0},{0},{0},0,false,{1,0,0,0},{1,0,0,0},{1,0,0,0}},
  {&Wire1,WRIST_ADDRESS,"wrist",{0},{0},{0},0,{0},{0},{0},0,false,{1,0,0,0},{1,0,0,0},{1,0,0,0}}
};

enum ControllerState { WARMUP, CALIBRATING, DISARMED, RUNNING, FAULT, DIAGNOSTIC, SERVO_TEST };
enum CalibrationPhase { CAL_PREP, CAL_STATIONARY_COLLECTION };
ControllerState state=WARMUP;
CalibrationPhase calibrationPhase=CAL_PREP;
const char *faultReason="none";
uint8_t faultMask=0; // bit 0 thumb, bit 1 pinkie, bit 2 wrist; latched
bool sensorsInitialized=false, warmupComplete=false, calibrationValid=false;
bool neutralPoseCaptured=false, stationaryNow=false, mountMapValid=false;
uint32_t warmupStartMs=0, calPhaseStartMs=0, calCollectStartMs=0;
uint32_t nextSampleUs=0,nextServoUs=0,nextStatusUs=0,nextProgressMs=0;

float accelHistory[NUM_IMU][STILL_WINDOW_SAMPLES][3]={};
float gyroHistory[NUM_IMU][STILL_WINDOW_SAMPLES][3]={};
uint8_t historyIndex=0,historyCount=0;
uint16_t stationaryRunSamples=0;
bool previousStationary=false;

float relativeAngles[3]={0,0,0}; // roll X, pitch Y, yaw Z, unwrapped degrees
float accumulatedAngles[3]={0,0,0}; // unfiltered unwrapped orientation
float previousRawEuler[3]={0,0,0};
bool eulerInitialized=false,pitchSingularityLatched=false;
bool orientationReferenceReady=false;
float gripValue=0.0f;
float rawGripAngleDeg=0.0f,gripAxisAngleDeg=NAN;
float clawProgressTarget=0.0f,clawProgress=0.0f;
float simulatedTarget[5]={0.5f,0.5f,0.5f,0.5f,0.0f}; // config-independent 0..1 previews
float requestedServoDeg[5];
float slewedServoDeg[5];
int transmittedServoDeg[5]={0,0,0,0,0};
uint32_t lastServoUpdateUs=0;
uint32_t lastServoStepUs[5]={0,0,0,0,0};
uint8_t limitViolationMask=0;
bool clawCloseTimerActive=false,clawTimeoutLatched=false;
uint32_t clawClosingSinceMs=0;
uint32_t lastValidSensorSampleUs=0;
uint8_t validSensorMask=0;
int testServoIndex=-1;
float testTargetDeg=0.0f;
bool servoAttachAttempted[5]={false,false,false,false,false};
bool servoAttached[5]={false,false,false,false,false};

Servo servo_claw_star,servo_claw_heart,servo_base,servo_middle,servo_top;
Servo *const servos[5]={&servo_claw_star,&servo_claw_heart,&servo_base,&servo_middle,&servo_top};
char commandBuffer[80]; size_t commandLength=0; bool commandOverflow=false;

// ------------------------- Non-blocking serial -------------------------
void serialPrintfIfRoom(const char *fmt,...) {
  char line[320]; va_list ap; va_start(ap,fmt);
  int n=vsnprintf(line,sizeof(line),fmt,ap); va_end(ap);
  if (n>0 && n<(int)sizeof(line) && Serial.availableForWrite()>=n)
    Serial.write((const uint8_t*)line,(size_t)n);
}
void serialLineIfRoom(const char *line) {
  size_t n=strlen(line);
  if (n+1<320 && Serial.availableForWrite()>=(int)n+1) {
    Serial.write((const uint8_t*)line,n); Serial.write('\n');
  }
}

// -------------------------------- Math ---------------------------------
Quaternion qMultiply(const Quaternion&a,const Quaternion&b) {
  return {a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
          a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
          a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
          a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
Quaternion qConjugate(const Quaternion&q) { return {q.w,-q.x,-q.y,-q.z}; }
void qNormalize(Quaternion&q) {
  float n2=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
  if (!(n2>1.0e-12f) || !isfinite(n2)) { q={1,0,0,0}; return; }
  float s=1.0f/sqrtf(n2); q.w*=s;q.x*=s;q.y*=s;q.z*=s;
}
void qRotate(const Quaternion&q,const float in[3],float out[3]) {
  Quaternion v={0,in[0],in[1],in[2]};
  Quaternion r=qMultiply(qMultiply(q,v),qConjugate(q));
  out[0]=r.x;out[1]=r.y;out[2]=r.z;
}
void transformVector(int index,const float in[3],float out[3]) {
  // Until measured transforms are valid, diagnostics/fusion use raw local
  // axes provisionally. ARM remains blocked by mountMapValid and verification.
  if(!mountMapValid){out[0]=in[0];out[1]=in[1];out[2]=in[2];return;}
  float axisMapped[3]={0,0,0};
  for(int r=0;r<3;++r) for(int c=0;c<3;++c)
    axisMapped[r]+=SENSOR_AXIS_MAP[index][r][c]*in[c];
  qRotate(SENSOR_MOUNT_ROTATION[index],axisMapped,out);
}
bool validMountTransform(int i) {
  int rows[3]={0,0,0},cols[3]={0,0,0},a[3][3];
  for(int r=0;r<3;++r) for(int c=0;c<3;++c) {
    a[r][c]=SENSOR_AXIS_MAP[i][r][c];
    if(a[r][c]<-1||a[r][c]>1)return false;
    if(a[r][c]){++rows[r];++cols[c];}
  }
  for(int j=0;j<3;++j)if(rows[j]!=1||cols[j]!=1)return false;
  int det=a[0][0]*(a[1][1]*a[2][2]-a[1][2]*a[2][1])
         -a[0][1]*(a[1][0]*a[2][2]-a[1][2]*a[2][0])
         +a[0][2]*(a[1][0]*a[2][1]-a[1][1]*a[2][0]);
  const Quaternion&q=SENSOR_MOUNT_ROTATION[i];
  float qn=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
  return det==1&&isfinite(qn)&&fabsf(qn-1.0f)<0.01f;
}
Quaternion qFromAccel(float ax,float ay,float az) {
  float r=atan2f(ay,az),p=atan2f(-ax,sqrtf(ay*ay+az*az));
  float cr=cosf(r*.5f),sr=sinf(r*.5f),cp=cosf(p*.5f),sp=sinf(p*.5f);
  Quaternion q={cr*cp,sr*cp,cr*sp,-sr*sp};qNormalize(q);return q;
}
void qToEuler(const Quaternion&q,float&r,float&p,float&y) {
  float sr=2*(q.w*q.x+q.y*q.z),cr=1-2*(q.x*q.x+q.y*q.y);
  float sp=2*(q.w*q.y-q.z*q.x),sy=2*(q.w*q.z+q.x*q.y),cy=1-2*(q.y*q.y+q.z*q.z);
  r=atan2f(sr,cr)*RAD_TO_DEG_F;p=asinf(constrain(sp,-1.0f,1.0f))*RAD_TO_DEG_F;
  y=atan2f(sy,cy)*RAD_TO_DEG_F;
}
float wrap180(float x){while(x>180)x-=360;while(x< -180)x+=360;return x;}
float quaternionAngleMagnitudeDeg(Quaternion q){
  qNormalize(q);
  float vectorNorm=sqrtf(q.x*q.x+q.y*q.y+q.z*q.z);
  return 2.0f*atan2f(vectorNorm,fabsf(q.w))*RAD_TO_DEG_F;
}
bool gripBendAxisValid(){
  float norm2=GRIP_BEND_AXIS[0]*GRIP_BEND_AXIS[0]+
    GRIP_BEND_AXIS[1]*GRIP_BEND_AXIS[1]+GRIP_BEND_AXIS[2]*GRIP_BEND_AXIS[2];
  return isfinite(norm2)&&fabsf(norm2-1.0f)<=0.01f;
}
float quaternionAngleAlongGripAxisDeg(Quaternion q){
  if(!gripBendAxisValid())return NAN;
  qNormalize(q);
  // Choose one quaternion hemisphere so q and -q give the same signed result.
  bool negate=q.w<0.0f;
  if(fabsf(q.w)<1.0e-7f){
    if(q.x!=0.0f)negate=q.x<0.0f;
    else if(q.y!=0.0f)negate=q.y<0.0f;
    else if(q.z!=0.0f)negate=q.z<0.0f;
  }
  if(negate){q.w=-q.w;q.x=-q.x;q.y=-q.y;q.z=-q.z;}
  float vectorNorm=sqrtf(q.x*q.x+q.y*q.y+q.z*q.z);
  if(vectorNorm<1.0e-8f)return 0.0f;
  float angle=2.0f*atan2f(vectorNorm,constrain(q.w,-1.0f,1.0f))*RAD_TO_DEG_F;
  float projection=(q.x*GRIP_BEND_AXIS[0]+q.y*GRIP_BEND_AXIS[1]+q.z*GRIP_BEND_AXIS[2])/vectorNorm;
  return angle*constrain(projection,-1.0f,1.0f);
}
float emaDeadzone(float x,float prev,float dz){
  if(fabsf(x-prev)<dz)return prev;
  return EMA_ALPHA*x+(1-EMA_ALPHA)*prev;
}
float clampMap(float x,float inMin,float inMax,float outMin,float outMax){
  if(fabsf(inMax-inMin)<1e-6f)return outMin;
  x=constrain(x,fminf(inMin,inMax),fmaxf(inMin,inMax));
  float y=outMin+(x-inMin)*(outMax-outMin)/(inMax-inMin);
  return constrain(y,fminf(outMin,outMax),fmaxf(outMin,outMax));
}
float mapPiecewiseNeutral(float input,float inMin,float inMax,float outMin,float neutral,float outMax){
  if(input<0) return clampMap(input,inMin,0,outMin,neutral);
  return clampMap(input,0,inMax,neutral,outMax);
}

// ----------------------------- I2C/IMU ---------------------------------
bool writeReg(Imu&m,uint8_t reg,uint8_t value){
  m.bus->beginTransmission(m.addr);m.bus->write(reg);m.bus->write(value);
  return m.bus->endTransmission()==0;
}
int readReg(Imu&m,uint8_t reg){
  m.bus->beginTransmission(m.addr);m.bus->write(reg);
  if(m.bus->endTransmission(false)!=0)return -1;
  if(m.bus->requestFrom(m.addr,(uint8_t)1)!=1)return -1;
  return m.bus->read();
}
bool initImu(Imu&m){
  if(readReg(m,0x75)<0)return false; // accept clone WHO_AM_I values
  bool ok=true;ok&=writeReg(m,0x6B,0x01);ok&=writeReg(m,0x19,0x00);
  ok&=writeReg(m,0x1A,DLPF_CFG);ok&=writeReg(m,0x1B,GYRO_RANGE_REG);
  ok&=writeReg(m,0x1C,ACCEL_RANGE_REG);return ok;
}
bool readImu(Imu&m){
  m.bus->beginTransmission(m.addr);m.bus->write(0x3B);
  bool ok=m.bus->endTransmission(false)==0;
  if(ok)ok=m.bus->requestFrom(m.addr,(uint8_t)14)==14;
  if(ok){
    for(int i=0;i<7;++i){uint8_t h=m.bus->read(),l=m.bus->read();m.raw[i]=(int16_t)(((uint16_t)h<<8)|l);}
    m.temperatureC=m.raw[3]/340.0f+36.53f;
  }
  m.readOk=ok;return ok;
}
void updateSensorVectors(){
  for(int i=0;i<NUM_IMU;++i){
    float a[3]={imus[i].raw[0]/ACCEL_LSB_PER_G,imus[i].raw[1]/ACCEL_LSB_PER_G,imus[i].raw[2]/ACCEL_LSB_PER_G};
    float g[3]={imus[i].raw[4]/GYRO_LSB_PER_DPS,imus[i].raw[5]/GYRO_LSB_PER_DPS,imus[i].raw[6]/GYRO_LSB_PER_DPS};
    transformVector(i,a,imus[i].accelG);transformVector(i,g,imus[i].gyroDps);
  }
}

// ----------------------- Stationary detection --------------------------
void resetStillWindow(){
  memset(accelHistory,0,sizeof(accelHistory));memset(gyroHistory,0,sizeof(gyroHistory));
  historyIndex=historyCount=0;stationaryNow=false;previousStationary=false;
}
void resetAngleTracking(){
  memset(relativeAngles,0,sizeof(relativeAngles));
  memset(accumulatedAngles,0,sizeof(accumulatedAngles));
  memset(previousRawEuler,0,sizeof(previousRawEuler));
  eulerInitialized=false;rawGripAngleDeg=0.0f;gripAxisAngleDeg=NAN;
}
bool updateStationary(){
  for(int i=0;i<NUM_IMU;++i)for(int a=0;a<3;++a){
    accelHistory[i][historyIndex][a]=imus[i].accelG[a];
    gyroHistory[i][historyIndex][a]=imus[i].gyroDps[a];
  }
  historyIndex=(historyIndex+1)%STILL_WINDOW_SAMPLES;
  if(historyCount<STILL_WINDOW_SAMPLES)++historyCount;
  if(historyCount<STILL_WINDOW_SAMPLES)return stationaryNow=false;
  bool still=true;
  for(int i=0;i<NUM_IMU;++i){
    float ax=imus[i].accelG[0],ay=imus[i].accelG[1],az=imus[i].accelG[2];
    float gx=imus[i].gyroDps[0],gy=imus[i].gyroDps[1],gz=imus[i].gyroDps[2];
    float amag=sqrtf(ax*ax+ay*ay+az*az),gmag=sqrtf(gx*gx+gy*gy+gz*gz);
    if(amag<STILL_ACCEL_MIN_G||amag>STILL_ACCEL_MAX_G||gmag>STILL_GYRO_MAX_DPS)still=false;
    for(int axis=0;axis<3;++axis){
      float am=0,am2=0,gm=0,gm2=0;
      for(int n=0;n<STILL_WINDOW_SAMPLES;++n){
        float av=accelHistory[i][n][axis],gv=gyroHistory[i][n][axis];
        am+=av;am2+=av*av;gm+=gv;gm2+=gv*gv;
      }
      am/=STILL_WINDOW_SAMPLES;gm/=STILL_WINDOW_SAMPLES;
      float avar=am2/STILL_WINDOW_SAMPLES-am*am;
      float gvar=gm2/STILL_WINDOW_SAMPLES-gm*gm;
      if(avar>STILL_ACCEL_VARIANCE_MAX_G2||gvar>STILL_GYRO_VARIANCE_MAX_DPS2)still=false;
    }
  }
  stationaryNow=still;return still;
}

// ----------------------------- State/fault -----------------------------
void resetClawTimer(bool clearTimeoutLatch=true){
  clawCloseTimerActive=false;clawClosingSinceMs=0;
  if(clearTimeoutLatch)clawTimeoutLatched=false;
}
void detachOneTracked(int i){
  // Query library state after attachment; cache is a fallback for cleanup.
  bool libraryReportsAttached=servos[i]->attached();
  if(servoAttachAttempted[i]&&(libraryReportsAttached||servoAttached[i]))servos[i]->detach();
  servoAttached[i]=false;servoAttachAttempted[i]=false;
}
void detachAllServos(){for(int i=0;i<5;++i)detachOneTracked(i);}
void releaseClawTorque(){detachOneTracked(0);detachOneTracked(1);}

void latchFault(const char*reason,uint8_t mask){
  if(state==FAULT){faultMask|=mask;return;}
  bool wasRunning=(state==RUNNING);
  bool wasTesting=(state==SERVO_TEST);
  state=FAULT;faultReason=reason;faultMask|=mask;
  calibrationValid=false;neutralPoseCaptured=false;
  resetClawTimer(strcmp(reason,"claw close-motion timeout")!=0);
  if(wasRunning)releaseClawTorque(); // arm joints retain last PWM; no new targets
  else if(wasTesting)detachAllServos();
  serialPrintfIfRoom("# FAULT: %s mask=0x%02X; CAL, ZERO and ARM required\n",faultReason,(unsigned)faultMask);
}

const char*stateText(ControllerState s){
  switch(s){case WARMUP:return"WARMUP";case CALIBRATING:return"CALIBRATING";case DISARMED:return"DISARMED";
    case RUNNING:return"RUNNING";case FAULT:return"FAULT";case DIAGNOSTIC:return"DIAGNOSTIC";case SERVO_TEST:return"SERVO_TEST";}
  return"?";
}
void clearCalibrationData(){
  calibrationValid=false;neutralPoseCaptured=false;orientationReferenceReady=false;
  for(int i=0;i<NUM_IMU;++i){
    memset(imus[i].gyroBias,0,sizeof(imus[i].gyroBias));
    memset(imus[i].gyroBiasSum,0,sizeof(imus[i].gyroBiasSum));
    memset(imus[i].accelSum,0,sizeof(imus[i].accelSum));
    imus[i].calibrationCount=0;imus[i].orientation={1,0,0,0};
    imus[i].trackingReference={1,0,0,0};imus[i].neutralPose={1,0,0,0};
  }
  resetAngleTracking();pitchSingularityLatched=false;gripValue=0;
  clawProgressTarget=clawProgress=0;
  validSensorMask=0;lastValidSensorSampleUs=0;
  resetStillWindow();resetClawTimer();
}

// ---------------------- Warmup/calibration ----------------------------
bool initializeSensors(){
  faultMask=0;bool ok=true;
  for(int i=0;i<NUM_IMU;++i)if(!initImu(imus[i])){
    serialPrintfIfRoom("# WARNING: %s IMU init failed\n",imus[i].name);
    faultMask|=(uint8_t)(1U<<i);ok=false;
  }
  sensorsInitialized=ok;return ok;
}
void beginWarmup(bool retryInit){
  detachAllServos();clearCalibrationData();
  if(retryInit&&!initializeSensors()){
    state=FAULT;faultReason="sensor init failed";
    serialPrintfIfRoom("# FAULT: %s mask=0x%02X\n",faultReason,(unsigned)faultMask);return;
  }
  if(!sensorsInitialized){state=FAULT;faultReason="sensor init failed";return;}
  state=WARMUP;warmupComplete=false;faultReason="none";warmupStartMs=millis();
  nextProgressMs=warmupStartMs;serialLineIfRoom("# WARMUP: servos remain detached");
}
void clearCalSums(){
  for(int i=0;i<NUM_IMU;++i){
    memset(imus[i].gyroBiasSum,0,sizeof(imus[i].gyroBiasSum));
    memset(imus[i].accelSum,0,sizeof(imus[i].accelSum));imus[i].calibrationCount=0;
  }
  stationaryRunSamples=0;resetStillWindow();
}
void beginCalibration(){
  if(!warmupComplete||!sensorsInitialized||state==RUNNING||state==SERVO_TEST){
    serialLineIfRoom("# CAL refused: wait for WARMUP to finish and DISARM first");return;
  }
  detachAllServos();clearCalibrationData();clearCalSums();
  state=CALIBRATING;calibrationPhase=CAL_PREP;calPhaseStartMs=millis();
  nextProgressMs=calPhaseStartMs;faultReason="none";
  serialLineIfRoom("# CAL prep: hold glove still; collection starts after 5 seconds");
}
bool allCalCountsReady(){
  for(int i=0;i<NUM_IMU;++i)if(imus[i].calibrationCount<CALIBRATION_REQUIRED_SAMPLES)return false;
  return true;
}
void collectCalibrationSample(){
  for(int i=0;i<NUM_IMU;++i){
    for(int a=0;a<3;++a){imus[i].gyroBiasSum[a]+=imus[i].gyroDps[a];imus[i].accelSum[a]+=imus[i].accelG[a];}
    ++imus[i].calibrationCount;
  }
  ++stationaryRunSamples;
}
void finishCalibration(bool success){
  if(!success){
    serialPrintfIfRoom("# CAL FAIL counts=%lu/%lu/%lu; retry CAL after checking sensors\n",
      (unsigned long)imus[0].calibrationCount,(unsigned long)imus[1].calibrationCount,(unsigned long)imus[2].calibrationCount);
    latchFault("insufficient continuous stationary calibration",0);return;
  }
  for(int i=0;i<NUM_IMU;++i){
    if(imus[i].calibrationCount<400)
      serialPrintfIfRoom("# WARNING: low calibration sample count for %s\n",imus[i].name);
    float inv=1.0f/imus[i].calibrationCount;
    for(int a=0;a<3;++a){
      imus[i].gyroBias[a]=(float)(imus[i].gyroBiasSum[a]*inv);
      imus[i].accelG[a]=(float)(imus[i].accelSum[a]*inv);
    }
    imus[i].orientation=qFromAccel(imus[i].accelG[0],imus[i].accelG[1],imus[i].accelG[2]);
    imus[i].trackingReference=imus[i].orientation;
  }
  orientationReferenceReady=true;calibrationValid=true;neutralPoseCaptured=false;
  state=DISARMED;resetStillWindow();
  serialLineIfRoom("# CAL OK: DISARMED; capture the intended neutral pose with ZERO");
}

// ---------------------------- Fusion -----------------------------------
void mahonyUpdate(Imu&m,float gxDps,float gyDps,float gzDps,float ax,float ay,float az,float dt){
  Quaternion&q=m.orientation;
  float gx=gxDps*DEG_TO_RAD_F,gy=gyDps*DEG_TO_RAD_F,gz=gzDps*DEG_TO_RAD_F;
  float norm=sqrtf(ax*ax+ay*ay+az*az);
  if(norm>1e-6f&&isfinite(norm)){
    float err=fabsf(norm-1.0f);
    float trust=1.0f-(err-ACCEL_TRUST_FULL_G_ERROR)/(ACCEL_TRUST_ZERO_G_ERROR-ACCEL_TRUST_FULL_G_ERROR);
    trust=constrain(trust,0.0f,1.0f);ax/=norm;ay/=norm;az/=norm;
    float vx=2*(q.x*q.z-q.w*q.y),vy=2*(q.w*q.x+q.y*q.z),vz=q.w*q.w-q.x*q.x-q.y*q.y+q.z*q.z;
    float ex=ay*vz-az*vy,ey=az*vx-ax*vz,ez=ax*vy-ay*vx;
    gx+=AHRS_KP*trust*ex;gy+=AHRS_KP*trust*ey;gz+=AHRS_KP*trust*ez;
  }
  Quaternion d=qMultiply(q,{0,gx,gy,gz});float hdt=.5f*dt;
  q.w+=d.w*hdt;q.x+=d.x*hdt;q.y+=d.y*hdt;q.z+=d.z*hdt;qNormalize(q);
}
void ensureTrackingReference(){
  if(orientationReferenceReady)return;
  for(int i=0;i<NUM_IMU;++i){
    imus[i].orientation=qFromAccel(imus[i].accelG[0],imus[i].accelG[1],imus[i].accelG[2]);
    imus[i].trackingReference=imus[i].orientation;
  }
  orientationReferenceReady=true;eulerInitialized=false;
}
void updateRelativeControl(){
  Quaternion wristRef=neutralPoseCaptured?imus[IDX_WRIST].neutralPose:imus[IDX_WRIST].trackingReference;
  Quaternion wristRel=qMultiply(qConjugate(wristRef),imus[IDX_WRIST].orientation);
  float r,p,y;qToEuler(wristRel,r,p,y);
  if(!eulerInitialized){
    accumulatedAngles[0]=r;accumulatedAngles[1]=p;accumulatedAngles[2]=y;
    relativeAngles[0]=r;relativeAngles[1]=p;relativeAngles[2]=y;
    previousRawEuler[0]=r;previousRawEuler[1]=p;previousRawEuler[2]=y;eulerInitialized=true;}
  else {
    bool singular=fabsf(p)>=EULER_SINGULARITY_LIMIT_DEG;
    if(singular&&state==RUNNING&&!pitchSingularityLatched){
      pitchSingularityLatched=true;latchFault("wrist Euler singularity",0);
    }
    if(!singular){
      accumulatedAngles[0]+=wrap180(r-previousRawEuler[0]);
      accumulatedAngles[2]+=wrap180(y-previousRawEuler[2]);
      relativeAngles[0]=emaDeadzone(accumulatedAngles[0],relativeAngles[0],ANGLE_DEADZONE_DEG);
      relativeAngles[2]=emaDeadzone(accumulatedAngles[2],relativeAngles[2],ANGLE_DEADZONE_DEG);
    }
    if(!singular&&!pitchSingularityLatched)accumulatedAngles[1]=p;
    if(!pitchSingularityLatched)relativeAngles[1]=emaDeadzone(accumulatedAngles[1],relativeAngles[1],ANGLE_DEADZONE_DEG);
    previousRawEuler[0]=r;previousRawEuler[1]=p;previousRawEuler[2]=y;
  }
  Quaternion thumbRef=neutralPoseCaptured?imus[IDX_THUMB].neutralPose:imus[IDX_THUMB].trackingReference;
  Quaternion pinkRef=neutralPoseCaptured?imus[IDX_PINKIE].neutralPose:imus[IDX_PINKIE].trackingReference;
  Quaternion currentDigits=qMultiply(qConjugate(imus[IDX_PINKIE].orientation),imus[IDX_THUMB].orientation);
  Quaternion zeroDigits=qMultiply(qConjugate(pinkRef),thumbRef);
  Quaternion delta=qMultiply(qConjugate(zeroDigits),currentDigits);qNormalize(delta);
  float angleMagnitude=quaternionAngleMagnitudeDeg(delta);
  rawGripAngleDeg=angleMagnitude;
  gripAxisAngleDeg=quaternionAngleAlongGripAxisDeg(delta);
  float span=GRIP_CLOSED_RELATIVE_DEG-GRIP_OPEN_RELATIVE_DEG;
  bool gripThresholdsValid=isfinite(GRIP_OPEN_RELATIVE_DEG)&&isfinite(GRIP_CLOSED_RELATIVE_DEG)&&
    isfinite(span)&&span>0.001f&&gripBendAxisValid()&&isfinite(gripAxisAngleDeg);
  float directionAdjustedAngle=GRIP_INVERT?-gripAxisAngleDeg:gripAxisAngleDeg;
  float grip=gripThresholdsValid?constrain((directionAdjustedAngle-GRIP_OPEN_RELATIVE_DEG)/span,0.0f,1.0f):0.0f;
  bool atCapturedOpenPose=neutralPoseCaptured&&angleMagnitude<=GRIP_NEUTRAL_TOLERANCE_DEG;
  if(atCapturedOpenPose)grip=0.0f;
  gripValue=emaDeadzone(grip,gripValue,GRIP_DEADZONE);
  clawProgressTarget=gripValue;
}
void updateFusion(uint32_t nowUs,uint32_t previousUs){
  ensureTrackingReference();
  float dt=previousUs?(nowUs-previousUs)*1.0e-6f:1.0f/SAMPLE_HZ;if(dt>.02f)dt=.02f;
  // Bias adapts only while DISARMED and fully stationary. It never learns a
  // user's intentional RUNNING motion as gyro bias.
  if(state==DISARMED&&stationaryNow&&calibrationValid)
    for(int i=0;i<NUM_IMU;++i)for(int a=0;a<3;++a)
      imus[i].gyroBias[a]+=DISARMED_BIAS_TRACK_ALPHA*(imus[i].gyroDps[a]-imus[i].gyroBias[a]);
  for(int i=0;i<NUM_IMU;++i)
    mahonyUpdate(imus[i],imus[i].gyroDps[0]-(calibrationValid?imus[i].gyroBias[0]:0),
      imus[i].gyroDps[1]-(calibrationValid?imus[i].gyroBias[1]:0),
      imus[i].gyroDps[2]-(calibrationValid?imus[i].gyroBias[2]:0),
      imus[i].accelG[0],imus[i].accelG[1],imus[i].accelG[2],dt);
  updateRelativeControl();
}

// ------------------- Simulated and physical targets --------------------
float axisInput(WristAxis axis){return relativeAngles[(uint8_t)axis];}
float targetFromAxisMap(float input,float inputMin,float inputMax,float outMin,float outMax,float neutral){
  if(!isfinite(input)||!isfinite(inputMin)||!isfinite(inputMax)||!isfinite(outMin)||
     !isfinite(outMax)||!isfinite(neutral)||inputMin>=0||inputMax<=0||
     outMin<0||outMin>180||outMax<0||outMax>180||neutral<0||neutral>180)return NAN;
  return mapPiecewiseNeutral(input,inputMin,inputMax,outMin,neutral,outMax);
}
void calculateServoTargets(){
  const WristAxis axes[3]={BASE_CONTROL_AXIS,MIDDLE_CONTROL_AXIS,TOP_CONTROL_AXIS};
  const float directions[3]={BASE_DIRECTION,MIDDLE_DIRECTION,TOP_DIRECTION};
  const float inputMins[3]={WRIST_X_INPUT_MIN_DEG,WRIST_Y_INPUT_MIN_DEG,WRIST_Z_INPUT_MIN_DEG};
  const float inputMaxs[3]={WRIST_X_INPUT_MAX_DEG,WRIST_Y_INPUT_MAX_DEG,WRIST_Z_INPUT_MAX_DEG};
  const float outputMins[3]={BASE_OUT_AT_INPUT_MIN_DEG,MIDDLE_OUT_AT_INPUT_MIN_DEG,TOP_OUT_AT_INPUT_MIN_DEG};
  const float outputMaxs[3]={BASE_OUT_AT_INPUT_MAX_DEG,MIDDLE_OUT_AT_INPUT_MAX_DEG,TOP_OUT_AT_INPUT_MAX_DEG};
  // Simulation is always available, even if every physical target is invalid.
  for(int j=0;j<3;++j){
    uint8_t axis=(uint8_t)axes[j];
    if((directions[j]!=1.0f&&directions[j]!=-1.0f)||
       !isfinite(inputMins[axis])||!isfinite(inputMaxs[axis])||
       inputMins[axis]>=0||inputMaxs[axis]<=0) simulatedTarget[j+2]=NAN;
    else simulatedTarget[j+2]=clampMap(axisInput(axes[j])*directions[j],inputMins[axis],inputMaxs[axis],0,1);
  }
  simulatedTarget[0]=gripValue; // 0 explicitly means OPEN; 1 means CLOSED
  simulatedTarget[1]=gripValue;
  clawProgressTarget=constrain(gripValue,0.0f,1.0f);

  requestedServoDeg[0]=(SERVO_CONFIG[0].clawOpenDeg>=0&&SERVO_CONFIG[0].clawClosedDeg>=0)
    ? SERVO_CONFIG[0].clawOpenDeg+clawProgressTarget*(SERVO_CONFIG[0].clawClosedDeg-SERVO_CONFIG[0].clawOpenDeg):NAN;
  requestedServoDeg[1]=(SERVO_CONFIG[1].clawOpenDeg>=0&&SERVO_CONFIG[1].clawClosedDeg>=0)
    ? SERVO_CONFIG[1].clawOpenDeg+clawProgressTarget*(SERVO_CONFIG[1].clawClosedDeg-SERVO_CONFIG[1].clawOpenDeg):NAN;
  for(int j=0;j<3;++j){
    uint8_t axis=(uint8_t)axes[j];
    float input=axisInput(axes[j])*directions[j];
    requestedServoDeg[j+2]=targetFromAxisMap(input,inputMins[axis],inputMaxs[axis],
      outputMins[j],outputMaxs[j],SERVO_CONFIG[j+2].neutralDeg);
  }
}

float pulseToAngle(const ServoUserConfig&c,float pulse){
  if(c.pulseMaxUs<=c.pulseMinUs)return NAN;
  return 180.0f*(pulse-c.pulseMinUs)/(c.pulseMaxUs-c.pulseMinUs);
}
bool angleProducesSafeCommand(float angle,const ServoUserConfig&c){
  if(!isfinite(angle)||!isfinite(c.safeMinDeg)||!isfinite(c.safeMaxDeg))return false;
  int lo=(int)ceilf(c.safeMinDeg),hi=(int)floorf(c.safeMaxDeg);
  if(lo>hi)return false;
  long command=lroundf(angle);
  return command>=lo&&command<=hi;
}
bool servoConfigValid(int i,bool testMode){
  const ServoUserConfig&c=SERVO_CONFIG[i];
  if(!isfinite(c.safeMinDeg)||!isfinite(c.safeMaxDeg)||!isfinite(c.neutralDeg)||
     !isfinite(c.startupDeg)||!isfinite(c.maxRateDegPerSec)||
     c.safeMinDeg<0||c.safeMaxDeg>180||c.safeMinDeg>=c.safeMaxDeg||
     c.neutralDeg<c.safeMinDeg||c.neutralDeg>c.safeMaxDeg||
     c.startupDeg<c.safeMinDeg||c.startupDeg>c.safeMaxDeg||
     c.maxRateDegPerSec<=0||c.pulseMinUs<MIN_PULSE_WIDTH||c.pulseMaxUs>MAX_PULSE_WIDTH||c.pulseMinUs>=c.pulseMaxUs||
     SERVO_ATTACH_NOMINAL_US<c.pulseMinUs||SERVO_ATTACH_NOMINAL_US>c.pulseMaxUs||
     fabsf(pulseToAngle(c,SERVO_ATTACH_NOMINAL_US)-c.startupDeg)>ATTACH_ANGLE_TOLERANCE_DEG) return false;
  int safeIntMin=(int)ceilf(c.safeMinDeg),safeIntMax=(int)floorf(c.safeMaxDeg);
  float attachAngle=pulseToAngle(c,SERVO_ATTACH_NOMINAL_US);
  if(safeIntMin>safeIntMax||attachAngle<c.safeMinDeg||attachAngle>c.safeMaxDeg||
     lroundf(attachAngle)<safeIntMin||lroundf(attachAngle)>safeIntMax)return false;
  if(i<2){
    if(!isfinite(c.clawOpenDeg)||!isfinite(c.clawClosedDeg)||
       c.clawOpenDeg<c.safeMinDeg||c.clawOpenDeg>c.safeMaxDeg||
       c.clawClosedDeg<c.safeMinDeg||c.clawClosedDeg>c.safeMaxDeg||
       fabsf(c.neutralDeg-c.clawOpenDeg)>0.01f||fabsf(c.clawOpenDeg-c.clawClosedDeg)<0.01f||
       !angleProducesSafeCommand(c.clawOpenDeg,c)||!angleProducesSafeCommand(c.clawClosedDeg,c))return false;
  } else {
    float outMin=i==2?BASE_OUT_AT_INPUT_MIN_DEG:(i==3?MIDDLE_OUT_AT_INPUT_MIN_DEG:TOP_OUT_AT_INPUT_MIN_DEG);
    float outMax=i==2?BASE_OUT_AT_INPUT_MAX_DEG:(i==3?MIDDLE_OUT_AT_INPUT_MAX_DEG:TOP_OUT_AT_INPUT_MAX_DEG);
    if(!isfinite(outMin)||!isfinite(outMax)||outMin<c.safeMinDeg||outMin>c.safeMaxDeg||
       outMax<c.safeMinDeg||outMax>c.safeMaxDeg||
       !angleProducesSafeCommand(outMin,c)||!angleProducesSafeCommand(outMax,c)||
       !angleProducesSafeCommand(c.neutralDeg,c))return false;
  }
  if(testMode&&(!isfinite(c.testMinDeg)||!isfinite(c.testMaxDeg)||
       c.testMinDeg<c.safeMinDeg||c.testMaxDeg>c.safeMaxDeg||
       c.testMinDeg>c.startupDeg||c.testMaxDeg<c.startupDeg))return false;
  if(testMode&&(ceilf(c.testMinDeg)>floorf(c.testMaxDeg)))return false;
  return true;
}
bool allServoConfigValid(bool testMode){for(int i=0;i<5;++i)if(!servoConfigValid(i,testMode))return false;return true;}
bool allArmGatesValid(){
  if(!VERIFY_SERVO_LIMITS||!VERIFY_SERVO_PULSE_RANGES||!VERIFY_NEUTRAL_AND_START_POSITIONS||
     !VERIFY_1500US_ATTACH_POSITION||!VERIFY_CLAW_CLEARANCE_TRAJECTORY||
     !VERIFY_SENSOR_MOUNT_TRANSFORMS||!VERIFY_SERVO_DIRECTIONS||!VERIFY_GRIP_MAPPING||
     !mountMapValid||!allServoConfigValid(false)||!gripBendAxisValid())return false;
  float p0=(SERVO_CONFIG[0].startupDeg-SERVO_CONFIG[0].clawOpenDeg)/
    (SERVO_CONFIG[0].clawClosedDeg-SERVO_CONFIG[0].clawOpenDeg);
  float p1=(SERVO_CONFIG[1].startupDeg-SERVO_CONFIG[1].clawOpenDeg)/
    (SERVO_CONFIG[1].clawClosedDeg-SERVO_CONFIG[1].clawOpenDeg);
  if(!isfinite(p0)||!isfinite(p1)||p0<0||p0>1||p1<0||p1>1||fabsf(p0-p1)>0.03f)return false;
  float clawRate=fminf(SERVO_CONFIG[0].maxRateDegPerSec/fabsf(SERVO_CONFIG[0].clawClosedDeg-SERVO_CONFIG[0].clawOpenDeg),
                       SERVO_CONFIG[1].maxRateDegPerSec/fabsf(SERVO_CONFIG[1].clawClosedDeg-SERVO_CONFIG[1].clawOpenDeg));
  if(!(clawRate>0)||!isfinite(clawRate))return false;
  float span0=fabsf(SERVO_CONFIG[0].clawClosedDeg-SERVO_CONFIG[0].clawOpenDeg);
  float span1=fabsf(SERVO_CONFIG[1].clawClosedDeg-SERVO_CONFIG[1].clawOpenDeg);
  float rateBudget0=1000.0f*(span0*(1.0f-CLAW_OPEN_RESET_PROGRESS)+1.0f)/SERVO_CONFIG[0].maxRateDegPerSec;
  float rateBudget1=1000.0f*(span1*(1.0f-CLAW_OPEN_RESET_PROGRESS)+1.0f)/SERVO_CONFIG[1].maxRateDegPerSec;
  // Allow for a 1 degree command-rounding step, one 50 Hz update, and millis precision.
  float requiredCloseMs=fmaxf(rateBudget0,rateBudget1)+SERVO_PERIOD_US/1000.0f+1.0f;
  if(!isfinite(requiredCloseMs)||CLAW_CLOSE_TIMEOUT_MS<requiredCloseMs)return false;
  if(BASE_CONTROL_AXIS==MIDDLE_CONTROL_AXIS||BASE_CONTROL_AXIS==TOP_CONTROL_AXIS||MIDDLE_CONTROL_AXIS==TOP_CONTROL_AXIS)return false;
  if(BASE_CONTROL_AXIS>WRIST_Z||MIDDLE_CONTROL_AXIS>WRIST_Z||TOP_CONTROL_AXIS>WRIST_Z)return false;
  if((BASE_DIRECTION!=1.0f&&BASE_DIRECTION!=-1.0f)||
     (MIDDLE_DIRECTION!=1.0f&&MIDDLE_DIRECTION!=-1.0f)||
     (TOP_DIRECTION!=1.0f&&TOP_DIRECTION!=-1.0f))return false;
  if(!isfinite(GRIP_OPEN_RELATIVE_DEG)||!isfinite(GRIP_CLOSED_RELATIVE_DEG)||
     GRIP_OPEN_RELATIVE_DEG<0.0f||GRIP_CLOSED_RELATIVE_DEG<=GRIP_OPEN_RELATIVE_DEG||!gripBendAxisValid())return false;
  if(!isfinite(WRIST_X_INPUT_MIN_DEG)||!isfinite(WRIST_X_INPUT_MAX_DEG)||
     !isfinite(WRIST_Y_INPUT_MIN_DEG)||!isfinite(WRIST_Y_INPUT_MAX_DEG)||
     !isfinite(WRIST_Z_INPUT_MIN_DEG)||!isfinite(WRIST_Z_INPUT_MAX_DEG)||
     WRIST_X_INPUT_MIN_DEG>=0||WRIST_X_INPUT_MAX_DEG<=0||
     WRIST_Y_INPUT_MIN_DEG>=0||WRIST_Y_INPUT_MAX_DEG<=0||
     WRIST_Z_INPUT_MIN_DEG>=0||WRIST_Z_INPUT_MAX_DEG<=0)return false;
  return true;
}
int safeRoundedAngle(float angle,int i,bool testMode){
  const ServoUserConfig&c=SERVO_CONFIG[i];
  float lo=testMode?c.testMinDeg:c.safeMinDeg,hi=testMode?c.testMaxDeg:c.safeMaxDeg;
  if(!isfinite(angle)||!isfinite(lo)||!isfinite(hi)||lo<0||hi>180||lo>hi)return -1;
  float clamped=constrain(angle,lo,hi);
  if(fabsf(clamped-angle)>0.001f)limitViolationMask|=(uint8_t)(1U<<i);
  int imin=(int)ceilf(lo),imax=(int)floorf(hi);
  if(imin>imax)return -1;
  return constrain((int)lroundf(clamped),imin,imax);
}

// -------------------------- Servo control ------------------------------
bool attachServo(int i){
  servos[i]->setPeriodHertz(SERVO_HZ);
  servoAttachAttempted[i]=true;
  int channel=servos[i]->attach(SERVO_CONFIG[i].pin,SERVO_CONFIG[i].pulseMinUs,SERVO_CONFIG[i].pulseMaxUs);
  (void)channel; // channel 0 may be valid in some ESP32Servo versions
  servoAttached[i]=servos[i]->attached();
  return servoAttached[i];
}
void faultClawTimeout(){
  clawTimeoutLatched=true;
  serialLineIfRoom("# CLAW CLOSE TIMEOUT: detaching both claws; no force/stall detection");
  latchFault("claw close-motion timeout",0);
}
float clawProgressRate(){
  float s0=fabsf(SERVO_CONFIG[0].clawClosedDeg-SERVO_CONFIG[0].clawOpenDeg);
  float s1=fabsf(SERVO_CONFIG[1].clawClosedDeg-SERVO_CONFIG[1].clawOpenDeg);
  if(s0<0.01f||s1<0.01f)return NAN;
  return fminf(SERVO_CONFIG[0].maxRateDegPerSec/s0,SERVO_CONFIG[1].maxRateDegPerSec/s1);
}
void observeClawClosing(uint32_t nowMs){
  if(state!=RUNNING||clawTimeoutLatched)return;
  // Small glove jitter cannot clear the timer. Require both an open target
  // and near-open actual progression before the closing episode is reset.
  if(clawProgressTarget<=CLAW_OPEN_RESET_PROGRESS&&clawProgress<=0.10f){
    clawCloseTimerActive=false;clawClosingSinceMs=0;
  } else if(!clawCloseTimerActive){
    clawCloseTimerActive=true;clawClosingSinceMs=nowMs;
  }
  if(clawCloseTimerActive&&(uint32_t)(nowMs-clawClosingSinceMs)>=CLAW_CLOSE_TIMEOUT_MS)faultClawTimeout();
}
void serviceRunServos(uint32_t nowUs){
  if(state!=RUNNING)return;
  uint32_t dtUs=nowUs-lastServoUpdateUs;
  if(dtUs>SERVO_PERIOD_US*5)dtUs=SERVO_PERIOD_US*5;
  calculateServoTargets();
  for(int i=0;i<5;++i){
    if(!isfinite(requestedServoDeg[i])||requestedServoDeg[i]<SERVO_CONFIG[i].safeMinDeg||
       requestedServoDeg[i]>SERVO_CONFIG[i].safeMaxDeg){
      latchFault("invalid runtime servo target",0);return;
    }
  }
  observeClawClosing(millis());
  if(state!=RUNNING)return;
  float dt=dtUs*1.0e-6f;
  float sharedRate=clawProgressRate();
  if(!isfinite(sharedRate)||sharedRate<=0){latchFault("invalid paired claw rate",0);return;}
  float progressionStep=sharedRate*dt;
  float proposedProgress=clawProgress+constrain(clawProgressTarget-clawProgress,-progressionStep,progressionStep);
  int clawCommands[2];float clawAngles[2];bool pairedStepAllowed=true;
  for(int i=0;i<2;++i){
    const ServoUserConfig&c=SERVO_CONFIG[i];
    clawAngles[i]=c.clawOpenDeg+proposedProgress*(c.clawClosedDeg-c.clawOpenDeg);
    clawCommands[i]=safeRoundedAngle(clawAngles[i],i,false);
    if(clawCommands[i]<0){latchFault("invalid paired claw command",0);return;}
    if(clawCommands[i]!=transmittedServoDeg[i]){
      float elapsedSec=(uint32_t)(nowUs-lastServoStepUs[i])*1.0e-6f;
      if(fabsf(clawCommands[i]-transmittedServoDeg[i])>
         SERVO_CONFIG[i].maxRateDegPerSec*elapsedSec+0.001f)pairedStepAllowed=false;
      if(!servoAttached[i]){latchFault("claw servo detached during run",0);return;}
    }
  }
  if(pairedStepAllowed){
    clawProgress=proposedProgress;
    for(int i=0;i<2;++i){
      slewedServoDeg[i]=clawAngles[i];
      if(clawCommands[i]!=transmittedServoDeg[i]){
        servos[i]->write(clawCommands[i]);transmittedServoDeg[i]=clawCommands[i];lastServoStepUs[i]=nowUs;
      }
    }
  }
  for(int i=2;i<5;++i){
    // Per-servo rate calculation uses actual elapsed time from the previous task.
    float maxFloatStep=SERVO_CONFIG[i].maxRateDegPerSec*dt;
    int target=safeRoundedAngle(requestedServoDeg[i],i,false);
    if(target<0){latchFault("invalid runtime servo target",0);return;}
    float d=target-slewedServoDeg[i];
    slewedServoDeg[i]+=constrain(d,-maxFloatStep,maxFloatStep);
    int candidate=safeRoundedAngle(slewedServoDeg[i],i,false);
    if(candidate<0||candidate==transmittedServoDeg[i])continue;
    int next=transmittedServoDeg[i]+(candidate>transmittedServoDeg[i]?1:-1);
    float minInterval=1000000.0f/SERVO_CONFIG[i].maxRateDegPerSec;
    if((uint32_t)(nowUs-lastServoStepUs[i])<minInterval)continue;
    next=constrain(next,(int)ceilf(SERVO_CONFIG[i].safeMinDeg),(int)floorf(SERVO_CONFIG[i].safeMaxDeg));
    if(!servoAttached[i]){latchFault("arm servo detached during run",0);return;}
    servos[i]->write(next);
    transmittedServoDeg[i]=next;lastServoStepUs[i]=nowUs;
  }
  lastServoUpdateUs=nowUs;
}
bool armNow(){
  uint32_t armNowUs=micros();
  bool fresh=validSensorMask==((1U<<NUM_IMU)-1U)&&lastValidSensorSampleUs!=0&&
    (uint32_t)(armNowUs-lastValidSensorSampleUs)<=2U*SAMPLE_PERIOD_US;
  for(int i=0;i<NUM_IMU;++i)fresh=fresh&&imus[i].readOk;
  bool nearNeutral=fabsf(relativeAngles[0])<=ARM_NEUTRAL_TOLERANCE_DEG&&
    fabsf(relativeAngles[1])<=ARM_NEUTRAL_TOLERANCE_DEG&&
    fabsf(relativeAngles[2])<=ARM_NEUTRAL_TOLERANCE_DEG&&
    fabsf(rawGripAngleDeg)<=GRIP_NEUTRAL_TOLERANCE_DEG;
  if(state!=DISARMED||!warmupComplete||!calibrationValid||!neutralPoseCaptured||
     !stationaryNow||!fresh||!nearNeutral||faultMask!=0){
    serialLineIfRoom("# ARM refused: require valid fresh sensors, CAL, ZERO, stationary near-neutral glove, and no fault");return false;
  }
  calculateServoTargets();
  if(!allArmGatesValid()){serialLineIfRoom("# ARM refused: USER CONFIGURATION incomplete or unverified");return false;}
  float p0=(SERVO_CONFIG[0].startupDeg-SERVO_CONFIG[0].clawOpenDeg)/
    (SERVO_CONFIG[0].clawClosedDeg-SERVO_CONFIG[0].clawOpenDeg);
  float p1=(SERVO_CONFIG[1].startupDeg-SERVO_CONFIG[1].clawOpenDeg)/
    (SERVO_CONFIG[1].clawClosedDeg-SERVO_CONFIG[1].clawOpenDeg);
  clawProgress=constrain(0.5f*(p0+p1),0.0f,1.0f);
  ESP32PWM::allocateTimer(0);ESP32PWM::allocateTimer(1);ESP32PWM::allocateTimer(2);ESP32PWM::allocateTimer(3);
  for(int i=0;i<5;++i){
    float attachAngle=pulseToAngle(SERVO_CONFIG[i],SERVO_ATTACH_NOMINAL_US);
    slewedServoDeg[i]=attachAngle;transmittedServoDeg[i]=(int)lroundf(attachAngle);
    lastServoStepUs[i]=micros();
    if(!attachServo(i)){detachAllServos();latchFault("partial servo attachment failure",0);return false;}
  }
  state=RUNNING;lastServoUpdateUs=micros();nextServoUs=lastServoUpdateUs+SERVO_PERIOD_US;
  resetClawTimer();serialLineIfRoom("# RUNNING: operator authorized; target slew starts from verified 1500us attach position");
  return true;
}

// ------------------------ Serial commands -----------------------------
void captureNeutral(){
  if(state!=DISARMED||!calibrationValid||!stationaryNow){
    serialLineIfRoom("# ZERO refused: successful CAL required; hold desired pose still in DISARMED");return;
  }
  for(int i=0;i<NUM_IMU;++i)imus[i].neutralPose=imus[i].orientation;
  neutralPoseCaptured=true;resetAngleTracking();eulerInitialized=true;
  gripValue=0;rawGripAngleDeg=0;gripAxisAngleDeg=0;clawProgressTarget=0;resetClawTimer();
  calculateServoTargets();serialLineIfRoom("# ZERO captured; simulated grip=OPEN; servos remain detached");
}
void enterDiagnostic(){
  if(state!=DISARMED||!warmupComplete){serialLineIfRoom("# DIAG requires completed WARMUP and DISARMED");return;}
  if(!orientationReferenceReady)ensureTrackingReference();
  state=DIAGNOSTIC;
  serialLineIfRoom("# DIAG: all servos detached; inspect raw/transformed axes and simulated targets");
}
bool validTestConfig(int i){
  const ServoUserConfig&c=SERVO_CONFIG[i];
  if(c.pulseMinUs<MIN_PULSE_WIDTH||c.pulseMaxUs>MAX_PULSE_WIDTH||c.pulseMinUs>=c.pulseMaxUs||
     SERVO_ATTACH_NOMINAL_US<c.pulseMinUs||SERVO_ATTACH_NOMINAL_US>c.pulseMaxUs||
     !isfinite(c.startupDeg)||c.startupDeg<0||c.startupDeg>180||
     !isfinite(c.maxRateDegPerSec)||c.maxRateDegPerSec<=0||
     !isfinite(c.testMinDeg)||!isfinite(c.testMaxDeg)||
     c.testMinDeg<0||c.testMaxDeg>180||c.testMinDeg>c.startupDeg||c.testMaxDeg<c.startupDeg||
     ceilf(c.testMinDeg)>floorf(c.testMaxDeg))return false;
  float attachAngle=pulseToAngle(c,SERVO_ATTACH_NOMINAL_US);
  int testMin=(int)ceilf(c.testMinDeg),testMax=(int)floorf(c.testMaxDeg);
  return fabsf(attachAngle-c.startupDeg)<=ATTACH_ANGLE_TOLERANCE_DEG&&
    attachAngle>=c.testMinDeg&&attachAngle<=c.testMaxDeg&&
    lroundf(attachAngle)>=testMin&&lroundf(attachAngle)<=testMax;
}
bool enterTest(int i){
  if(state!=DISARMED||!warmupComplete||i<0||i>=5||!VERIFY_SERVO_PULSE_RANGES||
     !VERIFY_1500US_ATTACH_POSITION||!VERIFY_TEST_SERVO_UNLOADED||!validTestConfig(i)){
    serialLineIfRoom("# TEST refused: DISARMED, measured pulse/start/test limits, and unloaded verification required");return false;
  }
  ESP32PWM::allocateTimer(0);ESP32PWM::allocateTimer(1);ESP32PWM::allocateTimer(2);ESP32PWM::allocateTimer(3);
  testServoIndex=i;testTargetDeg=SERVO_CONFIG[i].startupDeg;
  float attachAngle=pulseToAngle(SERVO_CONFIG[i],SERVO_ATTACH_NOMINAL_US);
  slewedServoDeg[i]=attachAngle;transmittedServoDeg[i]=(int)lroundf(attachAngle);lastServoStepUs[i]=micros();
  if(!attachServo(i)){detachAllServos();testServoIndex=-1;latchFault("test servo attachment failed",0);return false;}
  state=SERVO_TEST;lastServoUpdateUs=micros();nextServoUs=lastServoUpdateUs+SERVO_PERIOD_US;
  serialPrintfIfRoom("# TEST: %s only; unloaded; STEP + or STEP - moves %.1f degree\n",SERVO_CONFIG[i].name,MANUAL_TEST_STEP_DEG);
  return true;
}
void disarm(){
  if(state==FAULT){serialLineIfRoom("# DISARM refused: FAULT is latched; use CAL recovery, then ZERO and ARM");return;}
  if(state==WARMUP){serialLineIfRoom("# DISARM ignored during WARMUP; calibration remains available when warmup completes");return;}
  detachAllServos();
  if(state==SERVO_TEST){testServoIndex=-1;resetStillWindow();validSensorMask=0;lastValidSensorSampleUs=0;}
  if(state==CALIBRATING)clearCalibrationData();
  state=DISARMED;neutralPoseCaptured=false;resetClawTimer();
  serialLineIfRoom("# DISARMED: PWM detached; support the arm and issue ZERO before ARM");
}
void recoverAndCalibrate(){
  detachAllServos();state=DISARMED;faultMask=0;clearCalibrationData();
  serialLineIfRoom("# CAL recovery: support the mechanism; reinitializing sensors");
  if(!initializeSensors()){state=FAULT;faultReason="sensor init failed during recovery";return;}
  warmupComplete=false;warmupStartMs=millis();state=WARMUP;nextProgressMs=warmupStartMs;
}
void processCommand(char*line){
  while(*line==' '||*line=='\t')++line;
  for(char*p=line;*p;++p)if(*p>='a'&&*p<='z')*p-=('a'-'A');
  if(!*line)return;
  if(!strcmp(line,"CAL")||!strcmp(line,"C")){
    if(state==FAULT||!sensorsInitialized||state==RUNNING)recoverAndCalibrate();
    else beginCalibration();return;
  }
  if(!strcmp(line,"ZERO")||!strcmp(line,"Z")){captureNeutral();return;}
  if(!strcmp(line,"ARM")){armNow();return;}
  if(!strcmp(line,"DISARM")){disarm();return;}
  if(!strcmp(line,"ESTOP")||!strcmp(line,"STOP")||!strcmp(line,"X")){
    detachAllServos();state=FAULT;faultReason="operator emergency stop";
    calibrationValid=false;neutralPoseCaptured=false;resetClawTimer();
    serialLineIfRoom("# ESTOP: PWM detached, not power-cut; arm may collapse; use physical servo-power cutoff");return;
  }
  if(!strcmp(line,"DIAG")){enterDiagnostic();return;}
  if(!strcmp(line,"EXIT")){
    if(state==DIAGNOSTIC)state=DISARMED;
    else if(state==SERVO_TEST){if(testServoIndex>=0)detachOneTracked(testServoIndex);testServoIndex=-1;
      resetStillWindow();validSensorMask=0;lastValidSensorSampleUs=0;neutralPoseCaptured=false;state=DISARMED;}
    serialLineIfRoom("# EXIT");return;
  }
  if(!strncmp(line,"TEST ",5)){enterTest(atoi(line+5));return;}
  if(!strncmp(line,"STEP ",5)&&state==SERVO_TEST&&testServoIndex>=0){
    const char*p=line+5;float dir=*p=='+'?1.0f:(*p=='-'?-1.0f:0.0f);
    if(dir==0){serialLineIfRoom("# STEP usage: STEP + or STEP -");return;}
    const ServoUserConfig&c=SERVO_CONFIG[testServoIndex];
    testTargetDeg=constrain(testTargetDeg+dir*MANUAL_TEST_STEP_DEG,c.testMinDeg,c.testMaxDeg);return;
  }
  serialLineIfRoom("# commands: CAL, ZERO, ARM, DISARM, DIAG, TEST 0..4, STEP +/-, EXIT, ESTOP");
}
void handleSerial(){
  uint8_t budget=32; // Bound serial parsing work per loop pass.
  while(Serial.available()>0&&budget--){char ch=(char)Serial.read();if(ch=='\r')continue;
    if(ch=='\n'){
      if(commandOverflow)serialLineIfRoom("# command too long");
      else{commandBuffer[commandLength]='\0';processCommand(commandBuffer);}
      commandLength=0;commandOverflow=false;
    }else if(!commandOverflow){
      if(commandLength+1<sizeof(commandBuffer))commandBuffer[commandLength++]=ch;else commandOverflow=true;
    }
  }
}

// ------------------------- Diagnostics ---------------------------------
const char*resetReasonText(esp_reset_reason_t r){
  switch(r){case ESP_RST_POWERON:return"power-on";case ESP_RST_EXT:return"external";case ESP_RST_SW:return"software";
    case ESP_RST_PANIC:return"panic";case ESP_RST_INT_WDT:return"interrupt-watchdog";case ESP_RST_TASK_WDT:return"task-watchdog";
    case ESP_RST_WDT:return"watchdog";case ESP_RST_DEEPSLEEP:return"deep-sleep";case ESP_RST_BROWNOUT:return"brownout";default:return"other";}
}
void logStatus(){
  if((int32_t)(micros()-nextStatusUs)<0)return;
  nextStatusUs+=STATUS_PERIOD_US;if((int32_t)(micros()-nextStatusUs)>(int32_t)STATUS_PERIOD_US)nextStatusUs=micros()+STATUS_PERIOD_US;
  calculateServoTargets();
  char line[680];
  int n=snprintf(line,sizeof(line),
    "STATE=%s cal=%lu/%lu/%lu stationary=%u tempC=%.1f,%.1f,%.1f "
    "biasT=%.3f,%.3f,%.3f biasP=%.3f,%.3f,%.3f biasW=%.3f,%.3f,%.3f "
    "R=%.2f P=%.2f Y=%.2f GripRawDeg=%.2f GripAxisDeg=%.2f Grip=%.3f SIM=[%.2f %.2f %.2f %.2f %.2f] "
    "deg=[%.1f %.1f %.1f %.1f %.1f] slew=[%.1f %.1f %.1f %.1f %.1f] tx=[%d %d %d %d %d] "
    "limit=0x%02X fault=0x%02X mountValid=%u mountVerified=%u clawTimeout=%u reason=%s\n",
    stateText(state),(unsigned long)imus[0].calibrationCount,(unsigned long)imus[1].calibrationCount,(unsigned long)imus[2].calibrationCount,
    (unsigned)stationaryNow,imus[0].temperatureC,imus[1].temperatureC,imus[2].temperatureC,
    imus[0].gyroBias[0],imus[0].gyroBias[1],imus[0].gyroBias[2],imus[1].gyroBias[0],imus[1].gyroBias[1],imus[1].gyroBias[2],
    imus[2].gyroBias[0],imus[2].gyroBias[1],imus[2].gyroBias[2],relativeAngles[0],relativeAngles[1],relativeAngles[2],rawGripAngleDeg,gripAxisAngleDeg,gripValue,
    simulatedTarget[0],simulatedTarget[1],simulatedTarget[2],simulatedTarget[3],simulatedTarget[4],
    requestedServoDeg[0],requestedServoDeg[1],requestedServoDeg[2],requestedServoDeg[3],requestedServoDeg[4],
    slewedServoDeg[0],slewedServoDeg[1],slewedServoDeg[2],slewedServoDeg[3],slewedServoDeg[4],
    transmittedServoDeg[0],transmittedServoDeg[1],transmittedServoDeg[2],transmittedServoDeg[3],transmittedServoDeg[4],
    (unsigned)limitViolationMask,(unsigned)faultMask,(unsigned)mountMapValid,(unsigned)VERIFY_SENSOR_MOUNT_TRANSFORMS,
    (unsigned)clawTimeoutLatched,faultReason);
  if(n>0&&n<(int)sizeof(line)&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,(size_t)n);
}
void logDiagnostic(){
  char line[768];
  int n=snprintf(line,sizeof(line),
    "DIAG rawT A=%.2f,%.2f,%.2f G=%.2f,%.2f,%.2f anatT A=%.2f,%.2f,%.2f G=%.2f,%.2f,%.2f "
    "rawP A=%.2f,%.2f,%.2f G=%.2f,%.2f,%.2f anatP A=%.2f,%.2f,%.2f G=%.2f,%.2f,%.2f "
    "rawW A=%.2f,%.2f,%.2f G=%.2f,%.2f,%.2f anatW A=%.2f,%.2f,%.2f G=%.2f,%.2f,%.2f "
    "relRPY=%.2f,%.2f,%.2f GripRawDeg=%.2f GripAxisDeg=%.2f Grip=%.3f SIM=[%.2f %.2f %.2f %.2f %.2f] deg=[%.1f %.1f %.1f %.1f %.1f]\n",
    imus[0].raw[0]/ACCEL_LSB_PER_G,imus[0].raw[1]/ACCEL_LSB_PER_G,imus[0].raw[2]/ACCEL_LSB_PER_G,
    imus[0].raw[4]/GYRO_LSB_PER_DPS,imus[0].raw[5]/GYRO_LSB_PER_DPS,imus[0].raw[6]/GYRO_LSB_PER_DPS,
    imus[0].accelG[0],imus[0].accelG[1],imus[0].accelG[2],imus[0].gyroDps[0],imus[0].gyroDps[1],imus[0].gyroDps[2],
    imus[1].raw[0]/ACCEL_LSB_PER_G,imus[1].raw[1]/ACCEL_LSB_PER_G,imus[1].raw[2]/ACCEL_LSB_PER_G,
    imus[1].raw[4]/GYRO_LSB_PER_DPS,imus[1].raw[5]/GYRO_LSB_PER_DPS,imus[1].raw[6]/GYRO_LSB_PER_DPS,
    imus[1].accelG[0],imus[1].accelG[1],imus[1].accelG[2],imus[1].gyroDps[0],imus[1].gyroDps[1],imus[1].gyroDps[2],
    imus[2].raw[0]/ACCEL_LSB_PER_G,imus[2].raw[1]/ACCEL_LSB_PER_G,imus[2].raw[2]/ACCEL_LSB_PER_G,
    imus[2].raw[4]/GYRO_LSB_PER_DPS,imus[2].raw[5]/GYRO_LSB_PER_DPS,imus[2].raw[6]/GYRO_LSB_PER_DPS,
    imus[2].accelG[0],imus[2].accelG[1],imus[2].accelG[2],imus[2].gyroDps[0],imus[2].gyroDps[1],imus[2].gyroDps[2],
    relativeAngles[0],relativeAngles[1],relativeAngles[2],rawGripAngleDeg,gripAxisAngleDeg,gripValue,
    simulatedTarget[0],simulatedTarget[1],simulatedTarget[2],simulatedTarget[3],simulatedTarget[4],
    requestedServoDeg[0],requestedServoDeg[1],requestedServoDeg[2],requestedServoDeg[3],requestedServoDeg[4]);
  if(n>0&&n<(int)sizeof(line)&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,(size_t)n);
}
void reportProgress(){
  uint32_t now=millis();if((int32_t)(now-nextProgressMs)<0)return;
  nextProgressMs=now+1000;
  if(state==WARMUP){
    serialPrintfIfRoom("# WARMUP %lu/%lu ms temperatures=%.1f,%.1f,%.1fC\n",
      (unsigned long)(now-warmupStartMs),(unsigned long)IMU_WARMUP_MS,
      imus[0].temperatureC,imus[1].temperatureC,imus[2].temperatureC);
  } else if(state==CALIBRATING){
    if(calibrationPhase==CAL_PREP)
      serialPrintfIfRoom("# CAL prep remaining=%lu ms\n",(unsigned long)(CALIBRATION_PREP_MS-(now-calPhaseStartMs)));
    else serialPrintfIfRoom("# CAL continuous=%u/%u stationary=%u\n",(unsigned)stationaryRunSamples,
         (unsigned)CALIBRATION_REQUIRED_SAMPLES,(unsigned)stationaryNow);
  }
}

// ----------------------------- Setup/loop ------------------------------
void setup(){
  Serial.setTxBufferSize(512);Serial.begin(SERIAL_BAUD);
  esp_reset_reason_t rr=esp_reset_reason();
  serialPrintfIfRoom("# ESP reset=%d (%s)\n",(int)rr,resetReasonText(rr));
  Wire.begin(SDA_A,SCL_A,I2C_FREQ);Wire1.begin(SDA_B,SCL_B,I2C_FREQ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);Wire1.setTimeOut(I2C_TIMEOUT_MS);
  mountMapValid=true;for(int i=0;i<NUM_IMU;++i)if(!validMountTransform(i))mountMapValid=false;
  if(!mountMapValid)serialLineIfRoom("# WARNING: axis map/quaternion invalid or left-handed; ARM disabled");
  sensorsInitialized=true;
  for(int i=0;i<NUM_IMU;++i)if(!initImu(imus[i])){
    serialPrintfIfRoom("# WARNING: %s IMU init failed\n",imus[i].name);
    faultMask|=(uint8_t)(1U<<i);sensorsInitialized=false;
  }
  if(sensorsInitialized){state=WARMUP;warmupStartMs=millis();nextProgressMs=warmupStartMs;
    serialLineIfRoom("# WARMUP: servos unattached; CAL will be accepted after warmup");}
  else{state=FAULT;faultReason="sensor initialization failed";}
  nextSampleUs=micros();nextStatusUs=micros()+STATUS_PERIOD_US;
  // No servo timer allocation, attach, write, or home move during setup.
}

void loop(){
  handleSerial();uint32_t now=micros();static uint32_t previousSampleUs=0;
  if((int32_t)(now-nextSampleUs)>=0){
    nextSampleUs+=SAMPLE_PERIOD_US;if((int32_t)(now-nextSampleUs)>(int32_t)SAMPLE_PERIOD_US)nextSampleUs=now+SAMPLE_PERIOD_US;
    uint32_t sampleUs=micros();
    if(state==WARMUP||state==CALIBRATING||state==DISARMED||state==DIAGNOSTIC||state==RUNNING){
      uint8_t sampleFaults=0;validSensorMask=0;
      for(int i=0;i<NUM_IMU;++i){
        if(readImu(imus[i]))validSensorMask|=(uint8_t)(1U<<i);
        else sampleFaults|=(uint8_t)(1U<<i);
      }
      if(sampleFaults)latchFault("latched I2C read failure",sampleFaults);
      else lastValidSensorSampleUs=micros();
      if(state!=FAULT){
        updateSensorVectors();bool still=updateStationary();
        if(state==WARMUP&&(uint32_t)(millis()-warmupStartMs)>=IMU_WARMUP_MS){
          warmupComplete=true;state=DISARMED;
          serialLineIfRoom("# WARMUP complete: DISARMED; send CAL when ready");
        }
        if(state==CALIBRATING){
          uint32_t ms=millis();
          if(calibrationPhase==CAL_PREP&&(uint32_t)(ms-calPhaseStartMs)>=CALIBRATION_PREP_MS){
            calibrationPhase=CAL_STATIONARY_COLLECTION;calCollectStartMs=ms;clearCalSums();
            serialLineIfRoom("# CAL collecting: keep all three IMUs still");
          } else if(calibrationPhase==CAL_STATIONARY_COLLECTION){
            if(still){
              if(!previousStationary)stationaryRunSamples=0;
              collectCalibrationSample();
            } else if(stationaryRunSamples>0){
              clearCalSums();serialLineIfRoom("# CAL reset: movement detected; hold still for a new continuous window");
            }
            previousStationary=still;
            if(allCalCountsReady())finishCalibration(true);
            else if((uint32_t)(ms-calCollectStartMs)>=CALIBRATION_TIMEOUT_MS)finishCalibration(false);
          }
        }
        if((state==DISARMED||state==DIAGNOSTIC||state==RUNNING)&&warmupComplete){
          if(!orientationReferenceReady)ensureTrackingReference();
          updateFusion(sampleUs,previousSampleUs);
          calculateServoTargets();
        }
      }
    }
    previousSampleUs=sampleUs;
  }
  now=micros();
  if(state==RUNNING&&(int32_t)(now-nextServoUs)>=0){
    nextServoUs+=SERVO_PERIOD_US;if((int32_t)(now-nextServoUs)>(int32_t)SERVO_PERIOD_US)nextServoUs=now+SERVO_PERIOD_US;
    serviceRunServos(now);
  } else if(state==SERVO_TEST&&(int32_t)(now-nextServoUs)>=0){
    nextServoUs+=SERVO_PERIOD_US;
    // Test mode uses the same actual-time slew and one-degree transmitted steps.
    int i=testServoIndex;
    if(i>=0){uint32_t dtUs=now-lastServoUpdateUs;if(dtUs>SERVO_PERIOD_US*5)dtUs=SERVO_PERIOD_US*5;
      float d=testTargetDeg-slewedServoDeg[i];slewedServoDeg[i]+=constrain(d,-SERVO_CONFIG[i].maxRateDegPerSec*dtUs*1e-6f,SERVO_CONFIG[i].maxRateDegPerSec*dtUs*1e-6f);
      int cand=safeRoundedAngle(slewedServoDeg[i],i,true);
      if(cand>=0&&cand!=transmittedServoDeg[i]&&(uint32_t)(now-lastServoStepUs[i])>=1000000.0f/SERVO_CONFIG[i].maxRateDegPerSec){
        int next=transmittedServoDeg[i]+(cand>transmittedServoDeg[i]?1:-1);
        next=constrain(next,(int)ceilf(SERVO_CONFIG[i].testMinDeg),(int)floorf(SERVO_CONFIG[i].testMaxDeg));
        if(servoAttached[i])servos[i]->write(next);transmittedServoDeg[i]=next;lastServoStepUs[i]=now;
      }
    }
    lastServoUpdateUs=now;
  }
  reportProgress();logStatus();
  static uint32_t lastDiagUs=0;
  if(state==DIAGNOSTIC&&(uint32_t)(now-lastDiagUs)>=STATUS_PERIOD_US){lastDiagUs=now;logDiagnostic();}
}

/*
 * Serial commands (newline terminated):
 *   CAL            start 5-second preparation, then continuous still calibration
 *   ZERO / Z       capture neutral pose after successful CAL; servos remain off
 *   ARM            explicit operator authorization; gated by every verification flag
 *   DISARM         detach all servos and require a new ZERO before ARM
 *   DIAG           raw/transformed axes, relative orientation and simulated targets
 *   TEST 0..4      attach only one verified unloaded servo; no motion until STEP
 *   STEP + / STEP - move that test servo by one-degree targets, rate limited
 *   EXIT           leave DIAG or detach the test servo
 *   ESTOP / STOP / X detach all PWM; this is not a power cutoff
 *
 * Calibrating servo settings safely:
 * - Keep servo power disconnected for initial sensor/DIAG work.
 * - For TEST, use only one servo with its linkage removed and a current-limited
 *   supply. Set its datasheet pulse endpoints and narrow test interval first.
 * - Measure mechanical limits with the arm supported; tune each neutral and
 *   startup position. Set startup to the actual servo angle represented by
 *   the library's nominal 1500us attach pulse. Do not rely on slew limiting to
 *   make an unknown physical starting position gentle.
 * - Verify the entire paired claw trajectory has clearance. Any timeout or
 *   angle limit is travel control only, never force/stall sensing.
 * - Sensor transforms: in DIAG, ZERO at rest, then move the wrist in X/pitch,
 *   roll and yaw separately. Compare raw and anatomical vectors; enforce a
 *   right-handed signed permutation and then tune the mount quaternion. Rotate
 *   the whole hand without bending fingers and confirm Grip stays near zero.
 *
 * Fault policy: a running sensor/claw timeout fault detaches both claw signals
 * (releasing their torque) and freezes the other joints at their last PWM values.
 * Holding torque can still be lost through power/brownout, so support the arm.
 * ESTOP and CAL detach all signals; either can let a gravity-loaded arm fall.
 * Provide an accessible physical servo-power cutoff. No software feature here
 * senses force, current, or a stalled motor. Use a current sensor, gripper force
 * sensor, or mechanical torque limiter for actual overload protection.
 * Yaw remains gyro-integrated and drifts without a magnetometer/reference.
 */