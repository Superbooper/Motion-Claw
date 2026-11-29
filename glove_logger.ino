/*
 * Glove IMU test data gatherer (ESP32, Arduino core) - all on-device.
 *
 * Three MPU6050 (GY-521) boards. The ESP32 has two I2C buses, and every board
 * defaults to address 0x68, so one bus carries two sensors:
 *   Bus A (Wire):  SDA GPIO21, SCL GPIO22 -> thumb  @0x68 (AD0 open/GND)
 *                                            pinkie @0x69 (AD0 wired to 3V3)
 *   Bus B (Wire1): SDA GPIO19, SCL GPIO26 -> wrist  @0x68
 * Change the table `imus[]` below to move sensors around.
 *
 * Serial Monitor at 921600 baud. Send one character:
 *   c = stream raw CSV (one line per cycle, all IMUs)
 *   r = stats capture (STAT_SAMPLES cycles, silent while sampling), then report:
 *       rate, jitter, I2C read time, failures, per-axis mean + std dev
 *   i = I2C scan of both buses (shows which addresses answer)
 *   w = live wrist accel x/y/z in g (averaged), Serial Plotter friendly
 *   p = live thumb-vs-pinkie view: per-axis difference, tilt difference, and a
 *       claw cue (+1 / 0 / -1) from the change in the CLAW_AXIS difference
 *   s = stop (idle)
 *   h = help
 *
 * CSV columns: t_us, then for each IMU i: axi,ayi,azi,gxi,gyi,gzi,rdi_us,oki
 * and finally work_us (time spent reading all IMUs, printing not included).
 *   t_us   = micros() at cycle start
 *   rdi_us = I2C read duration for IMU i
 *   oki    = 1 if the 14-byte read succeeded
 * Note: IMUs are read one after another, so their samples are offset by
 * roughly the read time (a few hundred us each).
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ---------------- Config (edit these) ----------------
#define SDA_A 21
#define SCL_A 22
#define SDA_B 19
#define SCL_B 26

#define I2C_FREQ      400000
#define SERIAL_BAUD   921600
#define SAMPLE_HZ     200
#define STAT_SAMPLES  2000      // 10 s at 200 Hz

// Live views (w / p commands)
#define AVG_N          10       // moving-average window in samples (tremor smoothing)
#define PRINT_EVERY    10       // print every N cycles (10 -> 20 lines/s at 200 Hz)
#define CLAW_AXIS      0        // axis used for the claw cue: 0=x, 1=y, 2=z
#define CLAW_THRESH_G  0.02f     // change in thumb-pinkie difference (g) per print that counts as motion

#define ACCEL_RANGE_REG 0x08    // 0x00=±2g  0x08=±4g   0x10=±8g    0x18=±16g
#define GYRO_RANGE_REG  0x08    // 0x00=±250 0x08=±500  0x10=±1000  0x18=±2000 dps
#define DLPF_CFG        0x03    // 0=260Hz(none) 1=184 2=94 3=44 4=21 5=10 6=5 Hz
// -----------------------------------------------------

#define NUM_IMU 3

static const uint32_t PERIOD_US = 1000000UL / SAMPLE_HZ;
static const double ACCEL_LSB_PER_G  = 16384.0 / (1 << (ACCEL_RANGE_REG >> 3));
static const double GYRO_LSB_PER_DPS = 131.0   / (1 << (GYRO_RANGE_REG  >> 3));

struct Imu {
  TwoWire *bus;
  uint8_t addr;
  const char *name;
  int16_t v[6];      // ax ay az gx gy gz (raw counts)
  uint32_t rd_us;
  bool ok;
};

Imu imus[NUM_IMU] = {
  { &Wire,  0x68, "thumb",  {0}, 0, false },
  { &Wire,  0x69, "pinkie", {0}, 0, false },   // AD0 -> 3V3
  { &Wire1, 0x68, "wrist",  {0}, 0, false },
};

// ---------- Stats accumulators ----------
struct ImuStats {
  double sum[6];
  double sq[6];
  double rdSum;
  uint32_t rdMax;
  uint32_t okCount;
  uint32_t fails;
};

struct Stats {
  ImuStats imu[NUM_IMU];
  double dtSum, dtSq;
  uint32_t dtMin, dtMax, late, dtCount;
  double workSum;
  uint32_t workMax;
  uint32_t cycles;
  uint32_t lastT;
  bool haveLast;
};

Stats st;

enum Mode { MODE_IDLE, MODE_STREAM, MODE_STATS, MODE_WRIST, MODE_PINCH };
Mode mode = MODE_IDLE;
uint32_t nextTick = 0;

// ---------- I2C helpers ----------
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
  int who = readReg(m, 0x75);  // WHO_AM_I: 0x68 on genuine MPU6050 at either address
  Serial.printf("# %s @0x%02X WHO_AM_I = 0x%02X%s\n", m.name, m.addr,
                who < 0 ? 0xFF : who, who < 0 ? "  (no response)" : "");
  if (who < 0) return false;
  bool ok = true;
  ok &= writeReg(m, 0x6B, 0x01);            // wake, clock = gyro X PLL
  delay(50);
  ok &= writeReg(m, 0x19, 0x00);            // sample rate divider 0
  ok &= writeReg(m, 0x1A, DLPF_CFG);        // low-pass filter
  ok &= writeReg(m, 0x1B, GYRO_RANGE_REG);
  ok &= writeReg(m, 0x1C, ACCEL_RANGE_REG);
  return ok;
}

// Burst-read accel(6) + temp(2) + gyro(6) from 0x3B
bool readImu(Imu &m) {
  TwoWire &w = *m.bus;
  uint32_t t0 = micros();
  w.beginTransmission(m.addr);
  w.write(0x3B);
  bool ok = (w.endTransmission(false) == 0);
  if (ok) ok = (w.requestFrom(m.addr, (uint8_t)14) == 14);
  if (ok) {
    int16_t raw[7];
    for (int i = 0; i < 7; i++) {
      uint8_t hi = w.read();
      uint8_t lo = w.read();
      raw[i] = (int16_t)((hi << 8) | lo);
    }
    m.v[0] = raw[0]; m.v[1] = raw[1]; m.v[2] = raw[2];  // accel
    m.v[3] = raw[4]; m.v[4] = raw[5]; m.v[5] = raw[6];  // gyro (skip temp)
  }
  m.rd_us = micros() - t0;
  m.ok = ok;
  return ok;
}

void scanBus(TwoWire &w, const char *label) {
  Serial.printf("# scan %s:", label);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
  }
  if (!found) Serial.print(" nothing found");
  Serial.println();
}

// ---------- Stats ----------
void statsReset() {
  memset(&st, 0, sizeof(st));
  st.dtMin = 0xFFFFFFFF;
}

void statsAdd(uint32_t now, uint32_t work_us) {
  if (st.haveLast) {
    uint32_t dt = now - st.lastT;
    st.dtSum += dt;
    st.dtSq  += (double)dt * dt;
    if (dt < st.dtMin) st.dtMin = dt;
    if (dt > st.dtMax) st.dtMax = dt;
    if (dt > PERIOD_US + PERIOD_US / 2) st.late++;
    st.dtCount++;
  }
  st.lastT = now;
  st.haveLast = true;

  st.workSum += work_us;
  if (work_us > st.workMax) st.workMax = work_us;

  for (int i = 0; i < NUM_IMU; i++) {
    ImuStats &s = st.imu[i];
    if (imus[i].rd_us > s.rdMax) s.rdMax = imus[i].rd_us;
    s.rdSum += imus[i].rd_us;
    if (!imus[i].ok) { s.fails++; continue; }
    s.okCount++;
    for (int k = 0; k < 6; k++) {
      double x = imus[i].v[k];
      s.sum[k] += x;
      s.sq[k]  += x * x;
    }
  }
  st.cycles++;
}

void statsReport() {
  Serial.println();
  Serial.println("=========== STATS REPORT ===========");
  Serial.printf("cycles: %lu   target: %d Hz   i2c: %d Hz   dlpf: %d\n",
                (unsigned long)st.cycles, SAMPLE_HZ, I2C_FREQ, DLPF_CFG);

  if (st.dtCount > 1) {
    double mean = st.dtSum / st.dtCount;
    double var = st.dtSq / st.dtCount - mean * mean;
    if (var < 0) var = 0;
    Serial.println("--- timing (cycle-to-cycle) ---");
    Serial.printf("actual rate: %.1f Hz\n", 1e6 / mean);
    Serial.printf("dt us: mean %.1f  std %.1f  min %lu  max %lu\n",
                  mean, sqrt(var), (unsigned long)st.dtMin, (unsigned long)st.dtMax);
    Serial.printf("late cycles (>1.5x period): %lu\n", (unsigned long)st.late);
    Serial.printf("work us (read all IMUs): mean %.0f  max %lu  (budget %lu)\n",
                  st.workSum / st.cycles, (unsigned long)st.workMax, (unsigned long)PERIOD_US);
  }

  static const char *names[6] = {"ax", "ay", "az", "gx", "gy", "gz"};
  for (int i = 0; i < NUM_IMU; i++) {
    ImuStats &s = st.imu[i];
    Serial.printf("--- IMU%d %s @0x%02X ---\n", i, imus[i].name, imus[i].addr);
    Serial.printf("I2C read us: mean %.0f  max %lu   failed reads: %lu / %lu\n",
                  s.rdSum / st.cycles, (unsigned long)s.rdMax,
                  (unsigned long)s.fails, (unsigned long)st.cycles);
    if (s.okCount < 2) { Serial.println("no good samples"); continue; }
    double mag2 = 0;
    for (int k = 0; k < 6; k++) {
      double mean = s.sum[k] / s.okCount;
      double var = s.sq[k] / s.okCount - mean * mean;
      if (var < 0) var = 0;
      double sd = sqrt(var);
      double scale = (k < 3) ? ACCEL_LSB_PER_G : GYRO_LSB_PER_DPS;
      const char *unit = (k < 3) ? "g" : "dps";
      if (k < 3) mag2 += (mean / scale) * (mean / scale);
      Serial.printf("  %s: mean %9.1f  std %7.2f counts   (%8.4f / %.4f %s)\n",
                    names[k], mean, sd, mean / scale, sd / scale, unit);
    }
    Serial.printf("  mean |accel| = %.4f g (about 1.0 if still)\n", sqrt(mag2));
  }
  Serial.println("Hold still: gyro means = bias to subtract, std = noise floor.");
  Serial.println("====================================");
  Serial.println("Send c / r / i / s / h");
}

// ---------- Live views (moving average + printing) ----------
// Indices into imus[] -- keep in sync with the table above.
#define IDX_THUMB   0
#define IDX_PINKIE  1
#define IDX_WRIST   2

float avgBuf[NUM_IMU][3][AVG_N];   // last AVG_N accel samples in g, per IMU per axis
uint8_t avgIdx = 0;
uint16_t avgCount = 0;
uint16_t printCounter = 0;
float prevClawDiff = 0;
bool havePrevClaw = false;

void liveReset() {
  memset(avgBuf, 0, sizeof(avgBuf));
  avgIdx = 0;
  avgCount = 0;
  printCounter = 0;
  havePrevClaw = false;
}

void avgPush() {
  uint8_t prev = (avgIdx + AVG_N - 1) % AVG_N;
  for (int i = 0; i < NUM_IMU; i++) {
    for (int k = 0; k < 3; k++) {
      // failed read: repeat the previous value instead of injecting a zero
      float x = imus[i].ok ? imus[i].v[k] / (float)ACCEL_LSB_PER_G
                           : (avgCount ? avgBuf[i][k][prev] : 0.0f);
      avgBuf[i][k][avgIdx] = x;
    }
  }
  avgIdx = (avgIdx + 1) % AVG_N;
  if (avgCount < AVG_N) avgCount++;
}

float avgGet(int i, int k) {
  float s = 0;
  for (int n = 0; n < avgCount; n++) s += avgBuf[i][k][n];
  return avgCount ? s / avgCount : 0.0f;
}

// Output uses label:value pairs so Arduino IDE's Serial Plotter can graph it.
void printLive(Mode m) {
  if (m == MODE_WRIST) {
    Serial.printf("wx:%.3f,wy:%.3f,wz:%.3f\n",
                  avgGet(IDX_WRIST, 0), avgGet(IDX_WRIST, 1), avgGet(IDX_WRIST, 2));
    return;
  }

  float t[3], p[3];
  for (int k = 0; k < 3; k++) {
    t[k] = avgGet(IDX_THUMB, k);
    p[k] = avgGet(IDX_PINKIE, k);
  }
  const float RAD2DEG = 57.2958f;
  float rollT  = atan2f(t[1], t[2]) * RAD2DEG;
  float pitchT = atan2f(-t[0], sqrtf(t[1] * t[1] + t[2] * t[2])) * RAD2DEG;
  float rollP  = atan2f(p[1], p[2]) * RAD2DEG;
  float pitchP = atan2f(-p[0], sqrtf(p[1] * p[1] + p[2] * p[2])) * RAD2DEG;

  float diffAxis = t[CLAW_AXIS] - p[CLAW_AXIS];
  int claw = 0;
  if (havePrevClaw) {
    float delta = diffAxis - prevClawDiff;
    if (delta > CLAW_THRESH_G) claw = 1;
    else if (delta < -CLAW_THRESH_G) claw = -1;
  }
  prevClawDiff = diffAxis;
  havePrevClaw = true;

  Serial.printf("dx:%.3f,dy:%.3f,dz:%.3f,dRoll:%.1f,dPitch:%.1f,claw:%d\n",
                t[0] - p[0], t[1] - p[1], t[2] - p[2],
                rollT - rollP, pitchT - pitchP, claw);
}

// ---------- Serial command handling ----------
void printHelp() {
  Serial.println("# commands: c = stream CSV, r = stats run, w = wrist live, p = pinch live, i = I2C scan, s = stop, h = help");
}

void printCsvHeader() {
  Serial.print("t_us");
  for (int i = 0; i < NUM_IMU; i++)
    Serial.printf(",ax%d,ay%d,az%d,gx%d,gy%d,gz%d,rd%d_us,ok%d", i, i, i, i, i, i, i, i);
  Serial.println(",work_us");
}

void startMode(Mode m) {
  mode = m;
  nextTick = micros() + PERIOD_US;
  if (m == MODE_STREAM) {
    for (int i = 0; i < NUM_IMU; i++)
      Serial.printf("# imu%d = %s @0x%02X\n", i, imus[i].name, imus[i].addr);
    printCsvHeader();
  } else if (m == MODE_WRIST || m == MODE_PINCH) {
    liveReset();
    Serial.println(m == MODE_WRIST ? "# wrist accel live (g). Send s to stop."
                                   : "# thumb-pinkie live. d = thumb minus pinkie. Send s to stop.");
  } else if (m == MODE_STATS) {
    statsReset();
    Serial.printf("# capturing %d samples (%.1f s)... keep glove in the pose you want to measure\n",
                  STAT_SAMPLES, (double)STAT_SAMPLES / SAMPLE_HZ);
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') startMode(MODE_STREAM);
    else if (c == 'r') startMode(MODE_STATS);
    else if (c == 'w') startMode(MODE_WRIST);
    else if (c == 'p') startMode(MODE_PINCH);
    else if (c == 'i') { mode = MODE_IDLE; scanBus(Wire, "bus A (21/22)"); scanBus(Wire1, "bus B (19/26)"); }
    else if (c == 's') { mode = MODE_IDLE; Serial.println("# idle"); }
    else if (c == 'h') printHelp();
  }
}

// ---------- Arduino entry points ----------
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);

  Wire.begin(SDA_A, SCL_A, I2C_FREQ);
  Wire1.begin(SDA_B, SCL_B, I2C_FREQ);
  Wire.setTimeOut(5);     // ms, so a dead sensor can't hang the loop
  Wire1.setTimeOut(5);

  Serial.println("# glove_logger start");
  Serial.printf("# accel LSB/g = %.0f   gyro LSB/dps = %.1f\n", ACCEL_LSB_PER_G, GYRO_LSB_PER_DPS);
  for (int i = 0; i < NUM_IMU; i++) {
    if (!initImu(imus[i])) Serial.printf("# WARNING: IMU%d (%s) init failed, check wiring / AD0\n", i, imus[i].name);
  }
  printHelp();
}

void loop() {
  handleSerial();
  if (mode == MODE_IDLE) return;

  uint32_t now = micros();
  if ((int32_t)(now - nextTick) < 0) return;      // not time yet (rollover-safe)
  nextTick += PERIOD_US;
  if ((int32_t)(now - nextTick) > (int32_t)PERIOD_US) nextTick = now + PERIOD_US;  // fell behind: resync

  for (int i = 0; i < NUM_IMU; i++) readImu(imus[i]);
  uint32_t work_us = micros() - now;

  if (mode == MODE_WRIST || mode == MODE_PINCH) {
    avgPush();
    if (++printCounter >= PRINT_EVERY) {
      printCounter = 0;
      printLive(mode);
    }
    return;
  }

  if (mode == MODE_STATS) {
    statsAdd(now, work_us);
    if (st.cycles >= STAT_SAMPLES) {
      mode = MODE_IDLE;
      statsReport();
    }
    return;
  }

  // MODE_STREAM
  char line[360];
  int n = snprintf(line, sizeof(line), "%lu", (unsigned long)now);
  for (int i = 0; i < NUM_IMU && n < (int)sizeof(line) - 90; i++) {
    n += snprintf(line + n, sizeof(line) - n, ",%d,%d,%d,%d,%d,%d,%lu,%d",
                  imus[i].v[0], imus[i].v[1], imus[i].v[2],
                  imus[i].v[3], imus[i].v[4], imus[i].v[5],
                  (unsigned long)imus[i].rd_us, imus[i].ok ? 1 : 0);
  }
  n += snprintf(line + n, sizeof(line) - n, ",%lu\n", (unsigned long)work_us);
  Serial.write((const uint8_t *)line, n);
}