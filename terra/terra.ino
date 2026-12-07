// Terra - right wall follower that maps the arena as it drives
// built for Terra Incognita, IPSC IT Fest 2026 at The Doon School
//
// ESP32, 5 VL53L0X lasers on an I2C mux, MPU6050 gyro, right wheel encoder,
// two N20 motors on a DRI0044 driver.
// board: ESP32 Dev Module, serial at 460800

#include <Wire.h>
#include <WiFi.h>
#include <VL53L0X.h>
#include <LittleFS.h>
#include "esp_system.h"
#include "esp_idf_version.h"
#include "esp_task_wdt.h"
#include "driver/gpio.h"
#if ESP_IDF_VERSION_MAJOR >= 5
#include "driver/pulse_cnt.h"
#else
#include "driver/pcnt.h"
#endif
#include <math.h>

// pins, double check these against the wiring before uploading
const int DIR1 = 26, PWM1 = 25;
const int DIR2 = 32, PWM2 = 33;
const int START_BTN = 15;
const int LED = 2;
#define MUX_ADDR 0x70

// flip these if a wheel spins the wrong way
bool FLIP_L = true;
bool FLIP_R = true;

// driving numbers. all of these came from test runs on our practice arena
int   BASE        = 150;
int   SLOW        = 110;
int   SLOW_START  = 450;
int   TARGET      = 110;   // distance we try to keep from the right wall
float KP          = 0.8;
float KA          = 1.5;
int   R2_OFFSET   = 30;   // R2 reads a bit short compared to R1
int   FRONT_STOP  = 170;   // closer than this = turn
int   FRONT_CLEAR = 300;
int   FR_STOP     = 50;
int   FR_CLEAR    = 80;
float PAR_MIN_DEG = 55;
int   PAR_TOL     = 15;
unsigned long STALL_MS = 500;
unsigned long KICK_MS  = 200;
unsigned long MIN_TURN_MS = 250;
unsigned long MAX_TURN_MS = 2500;
int   NO_WALL     = 300;
int   TURN        = 120;
int   TURN_SLOW   = 95;
float TURN_DEG    = 75;
float TURN_MAX_DEG = 200;
float ARC         = 0.30;
int   RAMP        = 35;

// map settings. the arena is 3 x 3 m, split into 100 mm cells
bool  AUTO_HOME     = true;
float HOME_MIN_TRAVEL = 3000;
float HOME_RADIUS   = 250;
float MM_PER_TICK   = 0.0992;   // measured on 5 Dec
float TRACK_START   = 145;
float START_X = 150, START_Y = 150, START_H = 0;
const int MAP_N = 30;
int   MAP_HIT = 3, MAP_MISS = 1, MAP_WALL_AT = 5, MAP_FREE_AT = -2;
int   MAP_RANGE    = 900;
int   MAP_RANGE_FL = 1000;
int   FL_MIN       = 150;
int   MAP_FREE_FAR = 400;
float ARENA = 3000;
int   UNSEEN_FILL = 20;
float EDGE_SKIP = 80;
float WALL_FIX_TOL = 250;

// every run is saved to flash so we can check it on the laptop later
const unsigned long LOG_EVERY_MS = 100;
File logFile;
bool logging = false;
int runNumber = 0;
unsigned long runStart = 0, lastLog = 0, lastFlush = 0, lastSpace = 0;

// lasers: front, front left, front right and two on the right side
const int CH_F = 0, CH_FL = 1, CH_FR = 2, CH_R1 = 5, CH_R2 = 6;
VL53L0X sF, sR1, sR2, sFL, sFR;
int toF = 0, toR1 = 0, toR2 = 0, toFL = 0, toFR = 0;
bool okFL = false, okFR = false;
int  rowFL = 0, rowFR = 0;
int hF[3] = {1200, 1200, 1200};

bool running = false;
bool turning = false;
unsigned long turnStart = 0;

// so we know why the board restarted
int bootReason = 0;
const char* reasonName(int r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWER_ON";
    case ESP_RST_EXT:      return "EXT_PIN";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "CRASH";
    case ESP_RST_INT_WDT:  return "WATCHDOG_INT";
    case ESP_RST_TASK_WDT: return "WATCHDOG_TASK";
    case ESP_RST_WDT:      return "WATCHDOG";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "OTHER";
  }
}
bool resetWasAccident(int r) {
  return r == ESP_RST_BROWNOUT || r == ESP_RST_PANIC || r == ESP_RST_INT_WDT ||
         r == ESP_RST_TASK_WDT || r == ESP_RST_WDT;
}

void muxSelect(uint8_t ch);

// right wheel encoder, counted by the ESP32's hardware counter.
// we tried interrupts first and they kept crashing the board
const int ENC_RA = 16, ENC_RB = 17;
bool encReady = false;
int32_t encBase = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
pcnt_unit_handle_t pcntUnit = NULL;
#endif

void initEncoder() {
  pinMode(ENC_RA, INPUT_PULLUP); pinMode(ENC_RB, INPUT_PULLUP);
#if ESP_IDF_VERSION_MAJOR >= 5
  pcnt_unit_config_t uc = {};
  uc.low_limit = -30000; uc.high_limit = 30000;
  if (pcnt_new_unit(&uc, &pcntUnit) != ESP_OK) return;
  pcnt_glitch_filter_config_t fc = {};
  fc.max_glitch_ns = 1000;
  pcnt_unit_set_glitch_filter(pcntUnit, &fc);
  pcnt_chan_config_t cc = {};
  cc.edge_gpio_num = ENC_RA; cc.level_gpio_num = ENC_RB;
  pcnt_channel_handle_t ch = NULL;
  if (pcnt_new_channel(pcntUnit, &cc, &ch) != ESP_OK) return;
  pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(ch, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_unit_enable(pcntUnit);
  pcnt_unit_clear_count(pcntUnit);
  pcnt_unit_start(pcntUnit);
#else
  pcnt_config_t c = {};
  c.pulse_gpio_num = ENC_RA; c.ctrl_gpio_num = ENC_RB;
  c.channel = PCNT_CHANNEL_0; c.unit = PCNT_UNIT_0;
  c.pos_mode = PCNT_COUNT_INC; c.neg_mode = PCNT_COUNT_DEC;
  c.lctrl_mode = PCNT_MODE_REVERSE; c.hctrl_mode = PCNT_MODE_KEEP;
  c.counter_h_lim = 30000; c.counter_l_lim = -30000;
  pcnt_unit_config(&c);
  pcnt_set_filter_value(PCNT_UNIT_0, 80);
  pcnt_filter_enable(PCNT_UNIT_0);
  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
#endif
  gpio_pullup_en((gpio_num_t)ENC_RA); gpio_pullup_en((gpio_num_t)ENC_RB);
  encReady = true;
}

int32_t readEnc() {
  if (!encReady) return 0;
  int c = 0;
#if ESP_IDF_VERSION_MAJOR >= 5
  pcnt_unit_get_count(pcntUnit, &c);
  if (c > 20000 || c < -20000) { encBase += c; pcnt_unit_clear_count(pcntUnit); c = 0; }
#else
  int16_t c16 = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &c16); c = c16;
  if (c > 20000 || c < -20000) { encBase += c; pcnt_counter_clear(PCNT_UNIT_0); c = 0; }
#endif
  return encBase + c;
}

// if the loop ever hangs the board resets and carries on with the same run
bool wdtOn = false;
void startLoopWdt() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = 3000; cfg.idle_core_mask = 0; cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(3, true);
#endif
  if (esp_task_wdt_add(NULL) == ESP_OK) wdtOn = true;
}
void feedWdt() { if (wdtOn) esp_task_wdt_reset(); }

// the map sits in RTC memory so a reset in the middle of a run doesn't wipe it
#define MAP_MAGIC 0x7E44A12Bu
struct MapState {
  uint32_t magic;
  int32_t  mapRun;
  float    x, y, h;
  float    travel;
  float    track;
  float    encSign;
  int8_t   lo[30][30];
  uint8_t  vis[30][30];
  uint32_t check;
};
RTC_NOINIT_ATTR MapState M;
RTC_NOINIT_ATTR uint32_t rtcActive;
RTC_NOINIT_ATTR uint32_t crumb;
RTC_NOINIT_ATTR uint32_t crumbMagic;
#define ACTIVE_MAGIC 0xAC71E000u
#define CRUMB_MAGIC  0x0C0FFEE5u
const char* const STEP_NAMES[] = {"none", "loopStart", "button", "gyro1", "readF", "gyro2", "readR1", "readR2",
                                  "gyro3", "readFL", "readFR", "waitSerial", "decide", "drive", "pose", "mapRays",
                                  "saveMap", "writeLog", "beginRun", "endRun", "i2cRestart"};
inline void step(uint32_t n) { crumb = n; crumbMagic = CRUMB_MAGIC; }
uint32_t mapCheck() { return M.magic ^ (uint32_t)M.mapRun ^ 0x5A5A1234u; }
bool mapValid(int run) { return M.magic == MAP_MAGIC && M.mapRun == run && M.check == mapCheck(); }

int32_t prevEnc = 0;
float   prevH = 0;
float   turnSumR = 0, turnSumH = 0;
float   trackMeas = 0;
long    signAcc = 0; bool signKnown = false;
unsigned long lastMapSave = 0;
uint8_t finalMap[30][30];

// MPU6050, we only need the z axis for turning
#define MPU 0x68
bool mpuOk = false;
float gBias = 115, gRate = 0, turnAngle = 0;   // 115 is what this MPU usually reads
unsigned long lastGyroUs = 0;

bool mpuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool mpuGz(int16_t &gz) {
  Wire.beginTransmission(MPU); Wire.write(0x47);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  gz = (int16_t)((hi << 8) | lo);
  return true;
}
float bootBias = 0; bool bootBiasOk = false;
void feedWdt();

// average a lot of readings, only trust it if the robot was sitting still
float measureBias(bool &ok) {
  long sum = 0; int n = 0; int16_t mn = 32767, mx = -32768;
  for (int i = 0; i < 100; i++) {
    int16_t g;
    if (mpuGz(g)) { sum += g; n++; if (g < mn) mn = g; if (g > mx) mx = g; }
    delay(2);
    if ((i & 15) == 0) feedWdt();
  }
  float b = n > 0 ? (float)sum / n : 0;
  ok = n > 40 && (mx - mn) < 700 && fabs(b) < 600;
  return b;
}
void calibrateGyro() {
  if (!mpuOk) return;
  bool ok; float b = measureBias(ok);
  if (ok && bootBiasOk && fabs(b - bootBias) > 40) {
    feedWdt(); delay(200); feedWdt();
    bool ok2; float b2 = measureBias(ok2);
    if (ok2) { float a = bootBias, c = b2; b = max(min(a, b), min(max(a, b), c)); }
    else b = bootBias;
  }
  for (int t = 0; t < 4 && !ok; t++) {
    feedWdt(); delay(250); feedWdt();
    b = measureBias(ok);
  }
  if (ok) gBias = b;
  else if (bootBiasOk) gBias = bootBias;
  lastGyroUs = micros();
}
void initGyro() {
  for (int i = 0; i < 5 && !mpuOk; i++) {
    feedWdt();
    muxSelect(7);
    if (!bootBiasOk) { mpuWrite(0x6B, 0x80); delay(150); }
    if (mpuWrite(0x6B, 0x01)) {
      delay(100);
      mpuWrite(0x1B, 0x08);
      mpuWrite(0x1A, 0x03);
      int16_t g;
      if (mpuGz(g)) mpuOk = true;
    }
    if (!mpuOk) delay(200);
  }
  for (int t = 0; t < 4 && mpuOk && !bootBiasOk; t++) {
    feedWdt();
    delay(t == 0 ? 500 : 400);
    feedWdt();
    bootBias = measureBias(bootBiasOk);
  }
  calibrateGyro();
}
void updateGyro() {
  if (!mpuOk) return;
  int16_t g;
  if (!mpuGz(g)) return;
  unsigned long now = micros();
  float dt = (now - lastGyroUs) / 1000000.0;
  lastGyroUs = now;
  if (dt > 0.5) dt = 0.5;
  gRate = (g - gBias) / 65.5;
  if (turning) turnAngle += fabs(gRate) * dt;
  if (running) M.h += gRate * dt;
}

void muxSelect(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

bool initSensor(VL53L0X &s, int ch) {
  for (int tries = 0; tries < 3; tries++) {
    muxSelect(ch);
    s.setTimeout(60);
    if (s.init()) { s.startContinuous(); return true; }
    delay(100);
  }
  return false;
}

int readSensor(VL53L0X &s, int ch, int &toCount, int last) {
  muxSelect(ch);
  int d = s.readRangeContinuousMillimeters();
  if (s.timeoutOccurred()) { toCount++; return last; }
  if (d < 30) return last;
  if (d > 1200) d = 1200;
  return d;
}

int readOptional(VL53L0X &s, int ch, bool &ok, int &toCount, int &inRow) {
  if (!ok) return -1;
  muxSelect(ch);
  int d = s.readRangeContinuousMillimeters();
  if (s.timeoutOccurred()) { toCount++; if (++inRow >= 6) ok = false; return -1; }
  inRow = 0;
  if (d < 30) return -1;
  if (d > 1200) d = 1200;
  return d;
}

// median of the last 3 readings, so one bad value can't start a turn
int median3(int a, int b, int c) {
  return max(min(a, b), min(max(a, b), c));
}

// motors
int outL = 0, outR = 0;

void setMotor(int dirPin, int pwmPin, int speed, bool flip) {
  if (flip) speed = -speed;
  digitalWrite(dirPin, speed >= 0 ? HIGH : LOW);
  analogWrite(pwmPin, constrain(abs(speed), 0, 255));
}

int rampTo(int cur, int want) {
  if ((cur > 0 && want < 0) || (cur < 0 && want > 0)) want = 0;
  if (want > cur + RAMP) return cur + RAMP;
  if (want < cur - RAMP) return cur - RAMP;
  return want;
}

void drive(int left, int right) {
  outL = rampTo(outL, left);
  outR = rampTo(outR, right);
  setMotor(DIR1, PWM1, outL, FLIP_L);
  setMotor(DIR2, PWM2, outR, FLIP_R);
}

void stopMotors() {
  outL = outR = 0;
  setMotor(DIR1, PWM1, 0, FLIP_L);
  setMotor(DIR2, PWM2, 0, FLIP_R);
}

void limitPair(int &l, int &r) {
  int m = max(abs(l), abs(r));
  if (m > 255) { l = (long)l * 255 / m; r = (long)r * 255 / m; }
}

// remembers that a run was going on, even after a crash
void setActive(bool on) {
  rtcActive = on ? (ACTIVE_MAGIC + (uint32_t)(M.mapRun & 0xFFF)) : 0;
  if (on) { File f = LittleFS.open("/active", "w"); if (f) { f.printf("%d", (int)M.mapRun); f.close(); } }
  else if (LittleFS.exists("/active")) LittleFS.remove("/active");
}

int readActiveRun() {
  File f = LittleFS.open("/active", "r");
  if (!f) return 0;
  int n = f.readString().toInt();
  f.close();
  return n;
}

void resetMap(int run) {
  memset(&M, 0, sizeof(M));
  M.magic = MAP_MAGIC; M.mapRun = run;
  M.x = START_X; M.y = START_Y; M.h = START_H;
  M.track = TRACK_START; M.encSign = 1;
  M.check = mapCheck();
}

void addCell(float x, float y, int delta) {
  int cx = (int)floorf(x / 100.0f), cy = (int)floorf(y / 100.0f);
  if (cx < 0 || cy < 0 || cx >= MAP_N || cy >= MAP_N) return;
  int v = M.lo[cy][cx] + delta;
  M.lo[cy][cx] = (int8_t)constrain(v, -60, 60);
}

float wrap360(float h) { if (!isfinite(h)) return 0; h = fmodf(h, 360.0f); if (h < 0) h += 360; return h; }

float mapHeading() {
  float h = wrap360(M.h);
  float snap = roundf(h / 90.0f) * 90.0f;
  if (fabs(h - snap) < 20) h = snap;
  return wrap360(h);
}

// dead reckoning from the encoder and gyro
void updatePose(char mode, bool turnJustEnded) {
  int32_t e = readEnc();
  int32_t de = e - prevEnc; prevEnc = e;
  float dH = M.h - prevH; prevH = M.h;

  if (!signKnown && mode == 'W' && outR > 60) {
    signAcc += de;
    if (labs(signAcc) > 500) { M.encSign = signAcc > 0 ? 1 : -1; signKnown = true; }
  }
  float dR = de * M.encSign * MM_PER_TICK;

  float d;
  if (mode == 'T') {
    d = 0;
    turnSumR += dR; turnSumH += dH;
  } else {
    d = dR - (dH * DEG_TO_RAD) * M.track / 2.0f;
  }
  if (turnJustEnded) {
    float th = fabs(turnSumH) * DEG_TO_RAD;
    if (th > 1.0) {
      float b = 2.0f * fabs(turnSumR) / th;
      if (b > 70 && b < 300) trackMeas = b;
    }
    turnSumR = turnSumH = 0;
  }

  float h = mapHeading() * DEG_TO_RAD;
  M.x += d * cosf(h);
  M.y += d * sinf(h);
  M.x = constrain(M.x, 50.0f, ARENA - 50);
  M.y = constrain(M.y, 50.0f, ARENA - 50);
  M.travel += fabs(d);

  int cx = (int)(M.x / 100), cy = (int)(M.y / 100);
  if (cx >= 0 && cy >= 0 && cx < MAP_N && cy < MAP_N) M.vis[cy][cx] = 1;
  addCell(M.x, M.y, -MAP_MISS);
}

// when we're parallel to a straight wall, use it to fix heading drift
void wallFix(int R1, int R2) {
  float h = wrap360(M.h);
  float snap = roundf(h / 90.0f) * 90.0f;
  float err = snap - h;
  if (fabs(err) > 30) return;
  M.h += 0.05f * err;

  float dw = (R1 + R2) / 2.0f + 80;
  int q = ((int)snap / 90) % 4;
  if (q == 0) {
    if (fabs((M.y - dw) - 0) < WALL_FIX_TOL) M.y += 0.2f * (dw - M.y);
  } else if (q == 1) {
    if (fabs((M.x + dw) - ARENA) < WALL_FIX_TOL) M.x += 0.2f * ((ARENA - dw) - M.x);
  } else if (q == 2) {
    if (fabs((M.y + dw) - ARENA) < WALL_FIX_TOL) M.y += 0.2f * ((ARENA - dw) - M.y);
  } else {
    if (fabs((M.x - dw) - 0) < WALL_FIX_TOL) M.x += 0.2f * (dw - M.x);
  }
}

// mark the cells along a laser beam as free and the end as wall
void mapRay(int dist, float offF, float offL, float angDeg, int maxRange) {
  if (dist < 30) return;
  float h = mapHeading() * DEG_TO_RAD;
  float c = cosf(h), s = sinf(h);
  float sx = M.x + offF * c - offL * s;
  float sy = M.y + offF * s + offL * c;
  float a = h + angDeg * DEG_TO_RAD;
  float ca = cosf(a), sa = sinf(a);
  bool hit = dist < maxRange;
  float freeTo = hit ? dist - 60 : MAP_FREE_FAR;
  for (float t = 50; t < freeTo; t += 50) addCell(sx + ca * t, sy + sa * t, -MAP_MISS);
  if (hit) {
    float hx = sx + ca * (dist + 30), hy = sy + sa * (dist + 30);
    if (hx > EDGE_SKIP && hy > EDGE_SKIP && hx < ARENA - EDGE_SKIP && hy < ARENA - EDGE_SKIP)
      addCell(hx, hy, MAP_HIT);
  }
}

uint8_t barrier[30][30], reach[30][30];
// turn the raw cell scores into the final map (wall / free / unknown)
void buildFinalMap() {
  static uint8_t seen[30][30];
  static uint8_t qx[900], qy[900];
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      int v = M.lo[y][x];
      finalMap[y][x] = v >= MAP_WALL_AT ? 2 : ((v <= MAP_FREE_AT || M.vis[y][x]) ? 1 : 0);
      if (M.vis[y][x]) finalMap[y][x] = 1;
    }
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      barrier[y][x] = 0;
      if (M.vis[y][x]) continue;
      for (int dy = -1; dy <= 1 && !barrier[y][x]; dy++)
        for (int dx = -1; dx <= 1; dx++) {
          int nx = x + dx, ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= MAP_N || ny >= MAP_N) continue;
          if (finalMap[ny][nx] == 2) { barrier[y][x] = 1; break; }
        }
    }
  memset(reach, 0, sizeof(reach));
  int head = 0, tail = 0;
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++)
      if (M.vis[y][x]) { reach[y][x] = 1; qx[tail] = x; qy[tail] = y; tail++; }
  if (tail == 0) return;
  const int dx4[4] = {1, -1, 0, 0}, dy4[4] = {0, 0, 1, -1};
  while (head < tail) {
    int x = qx[head], y = qy[head]; head++;
    for (int k = 0; k < 4; k++) {
      int nx = x + dx4[k], ny = y + dy4[k];
      if (nx < 0 || ny < 0 || nx >= MAP_N || ny >= MAP_N) continue;
      if (reach[ny][nx] || barrier[ny][nx]) continue;
      reach[ny][nx] = 1; qx[tail] = nx; qy[tail] = ny; tail++;
    }
  }
  memset(seen, 0, sizeof(seen));
  static uint8_t fill[30][30];
  memset(fill, 0, sizeof(fill));
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      if (reach[y][x] || seen[y][x] || barrier[y][x]) continue;
      head = tail = 0; bool edge = false; int freeSeen = 0;
      seen[y][x] = 1; qx[tail] = x; qy[tail] = y; tail++;
      while (head < tail) {
        int cx = qx[head], cy = qy[head]; head++;
        if (cx == 0 || cy == 0 || cx == MAP_N - 1 || cy == MAP_N - 1) edge = true;
        if (M.lo[cy][cx] <= MAP_FREE_AT) freeSeen++;
        for (int k = 0; k < 4; k++) {
          int nx = cx + dx4[k], ny = cy + dy4[k];
          if (nx < 0 || ny < 0 || nx >= MAP_N || ny >= MAP_N) continue;
          if (reach[ny][nx] || seen[ny][nx] || barrier[ny][nx]) continue;
          seen[ny][nx] = 1; qx[tail] = nx; qy[tail] = ny; tail++;
        }
      }
      if (!edge && tail >= UNSEEN_FILL && freeSeen * 10 <= tail * 3)
        for (int i = 0; i < tail; i++) fill[qy[i]][qx[i]] = 1;
    }
  memset(seen, 0, sizeof(seen));
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      if (seen[y][x] || finalMap[y][x] != 0) continue;
      head = tail = 0; bool edge = false;
      seen[y][x] = 1; qx[tail] = x; qy[tail] = y; tail++;
      while (head < tail) {
        int cx = qx[head], cy = qy[head]; head++;
        if (cx == 0 || cy == 0 || cx == MAP_N - 1 || cy == MAP_N - 1) edge = true;
        for (int k = 0; k < 4; k++) {
          int nx = cx + dx4[k], ny = cy + dy4[k];
          if (nx < 0 || ny < 0 || nx >= MAP_N || ny >= MAP_N) continue;
          if (seen[ny][nx] || finalMap[ny][nx] != 0) continue;
          seen[ny][nx] = 1; qx[tail] = nx; qy[tail] = ny; tail++;
        }
      }
      if (!edge && tail >= UNSEEN_FILL)
        for (int i = 0; i < tail; i++) fill[qy[i]][qx[i]] = 1;
    }

  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      if (fill[y][x]) { if (M.lo[y][x] > MAP_FREE_AT) finalMap[y][x] = 2; continue; }
      if (!barrier[y][x] || finalMap[y][x] == 2 || finalMap[y][x] == 1) continue;
      bool touchFill = false, touchReach = false;
      for (int k = 0; k < 4; k++) {
        int nx = x + dx4[k], ny = y + dy4[k];
        if (nx < 0 || ny < 0 || nx >= MAP_N || ny >= MAP_N) continue;
        if (fill[ny][nx]) touchFill = true;
        if (reach[ny][nx]) touchReach = true;
      }
      if (touchFill && !touchReach) finalMap[y][x] = 2;
    }
}

void saveMap(int run) {
  if (run <= 0) return;
  feedWdt();
  buildFinalMap();
  feedWdt();
  File f = LittleFS.open("/map" + String(run) + ".bin", "w");
  if (!f) return;
  uint8_t head[5] = {'M', 'A', 'P', '1', (uint8_t)MAP_N};
  f.write(head, 5);
  for (int y = 0; y < MAP_N; y++) f.write(finalMap[y], MAP_N);
  f.close();
}

// log files
int nextRunNumber() {
  int maxN = 0;
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) {
    String n = f.name();
    if (n.startsWith("/")) n = n.substring(1);
    if (n.startsWith("run") && n.endsWith(".csv")) {
      int k = n.substring(3, n.length() - 4).toInt();
      if (k > maxN) maxN = k;
    }
    f = root.openNextFile();
  }
  return maxN + 1;
}

bool flashLow() {
  return LittleFS.totalBytes() - LittleFS.usedBytes() < 40000;
}

void bootLog(const String &line) {
  Serial.println(line);
  File f = LittleFS.open("/boots.txt", "a");
  if (!f) return;
  if (f.size() > 6000) {
    f.close();
    f = LittleFS.open("/boots.txt", "w");
    if (!f) return;
  }
  f.println(line);
  f.close();
}

void startLog(bool resumed) {
  if (flashLow()) { Serial.println("LOG: flash full (type clear)"); logging = false; return; }
  runNumber = nextRunNumber();
  logFile = LittleFS.open("/run" + String(runNumber) + ".csv", "w");
  if (!logFile) { logging = false; return; }
  logging = true;
  if (resumed) logFile.printf("# RESUMED after reset: %s  map=%s run%d  pose=%.0f,%.0f,%.0f\n",
                              reasonName(bootReason), mapValid(M.mapRun) ? "KEPT" : "LOST", (int)M.mapRun, M.x, M.y, M.h);
  logFile.printf("# run %d v18 FR_STOP=%d PAR=%.0f/%d FL=%s FR=%s mpu=%s bootBias=%.1f bias=%.1f BASE=%d SLOW=%d SLOW_START=%d TARGET=%d KP=%.2f KA=%.2f R2_OFFSET=%d FRONT_STOP=%d FRONT_CLEAR=%d NO_WALL=%d TURN=%d ARC=%.2f RAMP=%d\n",
                 runNumber, FR_STOP, PAR_MIN_DEG, PAR_TOL, okFL ? "OK" : "OFF", okFR ? "OK" : "OFF", mpuOk ? "OK" : "NO", bootBias, gBias, BASE, SLOW, SLOW_START, TARGET, KP, KA, R2_OFFSET, FRONT_STOP, FRONT_CLEAR, NO_WALL, TURN, ARC, RAMP);
  logFile.println("ms,Fraw,F,R1,R2,FL,FR,mode,left,right,toF,toR1,toR2,loopMs,gyroRate,turnAngle,x,y,h,enc,trackMeas");
  logFile.flush();
  lastSpace = millis();
}

void writeLog(int Fraw, int F, int R1, int R2, int FL, int FR, char mode, int left, int right, int loopMs) {
  if (!logging) return;
  unsigned long now = millis();
  if (now - lastLog < LOG_EVERY_MS) return;
  lastLog = now;
  logFile.printf("%lu,%d,%d,%d,%d,%d,%d,%c,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%ld,%.0f\n",
                 now - runStart, Fraw, F, R1, R2, FL, FR, mode, left, right, toF, toR1, toR2, loopMs, gRate, turnAngle,
                 M.x, M.y, wrap360(M.h), (long)readEnc(), trackMeas);
  if (now - lastFlush > 500) { logFile.flush(); lastFlush = now; }
  if (now - lastSpace > 5000) {
    lastSpace = now;
    if (flashLow()) { logFile.println("# flash full - logging stopped"); logFile.close(); logging = false; }
  }
}

void stopLog(const char* reason) {
  if (!logging) return;
  logFile.printf("# end: %s  time=%lu ms  timeouts F=%d R1=%d R2=%d FL=%d FR=%d  pose=%.0f,%.0f,%.0f  travel=%.0f  track=%.0f  encSign=%.0f\n",
                 reason, millis() - runStart, toF, toR1, toR2, toFL, toFR, M.x, M.y, wrap360(M.h), M.travel, M.track, M.encSign);
  logFile.close();
  logging = false;
}

// sends saved runs to the laptop over USB (the Terra Link script picks them up)
int readExported() {
  File f = LittleFS.open("/exported.txt", "r");
  if (!f) return 0;
  int n = f.readString().toInt();
  f.close();
  return n;
}

const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
void sendBin(const String &path) {
  File f = LittleFS.open(path, "r");
  if (!f) return;
  Serial.printf("@FILE %s size=%u\n", path.c_str(), (unsigned)f.size());
  uint8_t buf[48];
  char out[72];
  while (f.available()) {
    int k = f.read(buf, sizeof(buf));
    if (k <= 0) break;
    int o = 0;
    for (int i = 0; i < k; i += 3) {
      uint32_t v = (uint32_t)buf[i] << 16;
      if (i + 1 < k) v |= (uint32_t)buf[i + 1] << 8;
      if (i + 2 < k) v |= buf[i + 2];
      out[o++] = B64[(v >> 18) & 63];
      out[o++] = B64[(v >> 12) & 63];
      out[o++] = (i + 1 < k) ? B64[(v >> 6) & 63] : '=';
      out[o++] = (i + 2 < k) ? B64[v & 63] : '=';
    }
    out[o] = 0;
    Serial.print("@B ");
    Serial.println(out);
    feedWdt();
  }
  f.close();
  Serial.printf("@END %s\n", path.c_str());
}

void sendFile(const String &path) {
  File f = LittleFS.open(path, "r");
  if (!f) return;
  Serial.printf("@FILE %s size=%u\n", path.c_str(), (unsigned)f.size());
  while (f.available()) {
    String line = f.readStringUntil('\n');
    Serial.print("@T ");
    Serial.println(line);
    feedWdt();
  }
  f.close();
  Serial.printf("@END %s\n", path.c_str());
}

void exportRuns() {
  int last = nextRunNumber() - 1;
  int from = readExported() + 1;
  Serial.printf("\n@HELLO TERRA fw=v18 runs_last=%d from=%d\n", last, from);
  for (int n = from; n <= last; n++) {
    String path = "/run" + String(n) + ".csv";
    if (LittleFS.exists(path)) sendFile(path);
    String mp = "/map" + String(n) + ".bin";
    if (LittleFS.exists(mp)) sendBin(mp);
  }
  if (LittleFS.exists("/boots.txt")) sendFile("/boots.txt");
  Serial.printf("@DONE last=%d\n", last);
}

char cmd[24];
int cmdLen = 0;

void runCmd() {
  cmd[cmdLen] = 0;
  if (cmd[0] == 'X') exportRuns();
  else if (cmd[0] == 'A') {
    int n = atoi(cmd + 1);
    if (n > 0) {
      File f = LittleFS.open("/exported.txt", "w"); if (f) { f.printf("%d", n); f.close(); }
      LittleFS.remove("/boots.txt");
    }
  }
  else if (strcmp(cmd, "clear") == 0) {
    if (wdtOn) esp_task_wdt_delete(NULL);
    LittleFS.format();
    if (wdtOn) esp_task_wdt_add(NULL);
    Serial.println("All logs cleared.");
  }
  cmdLen = 0;
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (cmdLen > 0) runCmd(); }
    else if (cmdLen < (int)sizeof(cmd) - 1) cmd[cmdLen++] = c;
  }
}

// start and stop a run
unsigned long stallSince = 0, backUntil = 0;
int32_t stallEnc = 0;
int stallCount = 0;

void beginRun(bool resumed, int activeRun) {
  step(18);
  running = true;
  digitalWrite(LED, LOW);
  toF = toR1 = toR2 = 0;
  turning = false;
  stopMotors();
  feedWdt();
  delay(resumed ? 300 : 600);
  feedWdt();
  if (!mpuOk) initGyro(); else calibrateGyro();
  feedWdt();
  runStart = millis();
  lastLog = lastFlush = 0;
  bool keep = resumed && mapValid(activeRun);
  startLog(resumed);
  if (!keep) resetMap(runNumber);
  prevEnc = readEnc(); prevH = M.h;
  turnSumR = turnSumH = 0;
  signAcc = 0; signKnown = keep;
  lastMapSave = millis();
  stallSince = 0; backUntil = 0;
  setActive(true);
  feedWdt();
}

void endRun(const char* why) {
  step(19);
  running = false;
  turning = false;
  stopMotors();
  saveMap(runNumber);
  stopLog(why);
  setActive(false);
  Serial.printf("Run ended (%s). Map saved as /map%d.bin - plug in USB to show it.\n", why, runNumber);
}

// one button does both
bool lastBtn = HIGH;
unsigned long lastPress = 0;

void checkButton() {
  bool b = digitalRead(START_BTN);
  if (lastBtn == HIGH && b == LOW && millis() - lastPress > 300) {
    lastPress = millis();
    if (!running) beginRun(false, 0);
    else endRun("STOP button");
  }
  lastBtn = b;
}

bool okF = false, okR1 = false, okR2 = false;

void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();

  pinMode(DIR1, OUTPUT); pinMode(DIR2, OUTPUT);
  pinMode(PWM1, OUTPUT); pinMode(PWM2, OUTPUT);
  pinMode(START_BTN, INPUT_PULLUP);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);
  stopMotors();
  initEncoder();

  bootReason = (int)esp_reset_reason();

  Serial.begin(460800);
  delay(300);

  bool fsOk = LittleFS.begin(true);
  Serial.println(fsOk ? "LittleFS OK" : "LittleFS FAILED - logs off");

  bool rtcRun = (rtcActive & 0xFFFFF000u) == ACTIVE_MAGIC;
  bool fileRun = fsOk && LittleFS.exists("/active");
  bool wasRunning = fileRun || (rtcRun && resetWasAccident(bootReason));
  int activeRun = fileRun ? readActiveRun() : (rtcRun ? (int)(rtcActive & 0xFFF) : 0);
  String lastStep = "";
  if (crumbMagic == CRUMB_MAGIC && resetWasAccident(bootReason) && crumb < sizeof(STEP_NAMES) / sizeof(STEP_NAMES[0]))
    lastStep = String(" lastStep=") + STEP_NAMES[crumb];
  if (!resetWasAccident(bootReason)) rtcActive = 0;
  bool resume = wasRunning && resetWasAccident(bootReason);
  if (wasRunning && !resume) setActive(false);

  Wire.begin(21, 22);
  Wire.setClock(50000);
  Wire.setTimeOut(25);

  unsigned long t = millis();
  int attempts = 0;
  while (true) {
    attempts++;
    if (!okF)  okF  = initSensor(sF,  CH_F);
    if (!okR1) okR1 = initSensor(sR1, CH_R1);
    if (!okR2) okR2 = initSensor(sR2, CH_R2);
    if (okF && okR1 && okR2) break;
    Serial.printf("SENSOR FAILED  F:%s R1:%s R2:%s - retrying (check wires)\n",
                  okF ? "OK" : "FAIL", okR1 ? "OK" : "FAIL", okR2 ? "OK" : "FAIL");
    for (int i = 0; i < 10; i++) { handleSerial(); digitalWrite(LED, !digitalRead(LED)); delay(100); }
    if (attempts == 3) Wire.begin(21, 22);
  }
  okFL = initSensor(sFL, CH_FL);
  okFR = initSensor(sFR, CH_FR);
  initGyro();

  bootLog(String("# boot ms=") + millis() + " reason=" + reasonName(bootReason) +
          " sensorTries=" + attempts + " mpu=" + (mpuOk ? "OK" : "NO") + " bootBias=" + String((int)bootBias) + " enc=" + (encReady ? "OK" : "FAIL") + " FL=" + (okFL ? "OK" : "OFF") + " FR=" + (okFR ? "OK" : "OFF") +
          (wasRunning ? (resume ? " RESUMING_RUN" : " run_was_active_but_power_cycled") : "") +
          lastStep + (fileRun ? "" : (rtcRun ? " (flag from RTC)" : "")) +
          " setup_ms=" + (millis() - t));

  Serial.printf("FL: %s  FR: %s (map only)\n", okFL ? "OK" : "OFF", okFR ? "OK" : "OFF");
  Serial.printf("MPU: %s  bias=%.1f\n", mpuOk ? "OK" : "NOT FOUND (turns use time)", gBias);
  Serial.printf("Reset reason: %s\n", reasonName(bootReason));

  if (resume) {
    Serial.println("Reset during a run -> RESUMING by itself");
    beginRun(true, activeRun);
  } else {
    Serial.println("Ready. Press START.");
  }
  startLoopWdt();
}

int lastFraw = 1200, lastR1 = 1200, lastR2 = 1200;
unsigned long loopT = 0;

int i2cFailLoops = 0;
// last resort when the lasers stop answering
void restartI2C() {
  step(20);
  Wire.end();
  delay(5);
  Wire.begin(21, 22);
  Wire.setClock(50000);
  Wire.setTimeOut(25);
  initSensor(sF, CH_F); initSensor(sR1, CH_R1); initSensor(sR2, CH_R2);
  if (okFL) okFL = initSensor(sFL, CH_FL);
  if (okFR) okFR = initSensor(sFR, CH_FR);
  if (logging) logFile.printf("# I2C RESTART at %lu ms\n", millis() - runStart);
}

void loop() {
  feedWdt();
  step(1);
  unsigned long t0 = millis();
  int loopMs = (int)(t0 - loopT);
  loopT = t0;

  step(2);
  checkButton();

  // waiting for START. keep the I2C bus quiet here, gyro reads used to crash it
  if (!running) {
    stopMotors();
    digitalWrite(LED, HIGH);
    step(11);
    handleSerial();
    static unsigned long lastPrint = 0;
    if (millis() - lastPrint > 300) {
      lastPrint = millis();
      int f  = readSensor(sF,  CH_F,  toF,  lastFraw);
      int r1 = readSensor(sR1, CH_R1, toR1, lastR1);
      int r2 = readSensor(sR2, CH_R2, toR2, lastR2);
      int fl = readOptional(sFL, CH_FL, okFL, toFL, rowFL);
      int fr = readOptional(sFR, CH_FR, okFR, toFR, rowFR);
      lastFraw = f; lastR1 = r1; lastR2 = r2;
      hF[0] = hF[1] = hF[2] = f;
      Serial.printf("WAIT  F=%d  R1=%d  R2=%d  FL=%d  FR=%d  enc=%ld  %s\n",
                    f, r1, r2, fl, fr, (long)readEnc(), mpuOk ? "MPU OK" : "(NO MPU)");
    }
    delay(5);
    return;
  }

  step(3);
  updateGyro();
  int to0 = toF + toR1 + toR2;
  step(4);
  int Fraw = readSensor(sF,  CH_F,  toF,  lastFraw);  lastFraw = Fraw;
  step(5);
  step(6);
  int R1   = readSensor(sR1, CH_R1, toR1, lastR1);    lastR1 = R1;
  step(7);
  int R2r  = readSensor(sR2, CH_R2, toR2, lastR2);    lastR2 = R2r;
  step(8);
  updateGyro();
  if (toF + toR1 + toR2 - to0 >= 3) { if (++i2cFailLoops >= 3) { restartI2C(); i2cFailLoops = 0; } }
  else i2cFailLoops = 0;
  int R2   = (R2r >= 1200) ? 1200 : R2r + R2_OFFSET;
  step(9);
  int FLr  = readOptional(sFL, CH_FL, okFL, toFL, rowFL);
  if (FLr >= 0 && FLr < FL_MIN) FLr = -1;   // FL sometimes sees its own holder
  step(10);
  static uint8_t frTick = 0;
  static int lastFRr = -1;
  bool frNow = (++frTick >= 3) || turning;
  if (frNow) { frTick = 0; lastFRr = readOptional(sFR, CH_FR, okFR, toFR, rowFR); }
  int FRr  = lastFRr;

  hF[0] = hF[1]; hF[1] = hF[2]; hF[2] = Fraw;
  int F = median3(hF[0], hF[1], hF[2]);

  step(12);
  // fast on straights, slow down as the front wall gets close
  int spd;
  if (F >= SLOW_START)      spd = BASE;
  else if (F <= FRONT_STOP) spd = SLOW;
  else spd = SLOW + (long)(BASE - SLOW) * (F - FRONT_STOP) / (SLOW_START - FRONT_STOP);

  // wall ahead -> spin left until the front is clear
  unsigned long now = millis();
  bool wasTurning = turning;
  bool frClose = (FRr > 0 && FRr < FR_STOP) && R1 < NO_WALL;
  if (turning) {
    bool clear = (Fraw > FRONT_CLEAR) && (F > FRONT_STOP) && !(FRr > 0 && FRr < FR_CLEAR);
    bool parallel = R1 < NO_WALL && R2 < NO_WALL && abs(R1 - R2) < PAR_TOL;
    bool enough = mpuOk ? (turnAngle >= TURN_DEG || (turnAngle >= PAR_MIN_DEG && parallel))
                        : (now - turnStart > MIN_TURN_MS);
    if ((clear && enough) || now - turnStart > MAX_TURN_MS || (mpuOk && turnAngle > TURN_MAX_DEG)) turning = false;
  } else if (F < FRONT_STOP || frClose) {
    turning = true;
    turnStart = now;
    turnAngle = 0;
  }

  bool wall1 = R1 < NO_WALL;
  bool wall2 = R2 < NO_WALL;
  int left, right;
  char mode;

  if (turning) {
    int ts = (mpuOk && turnAngle > 60) ? TURN_SLOW : TURN;
    mode = 'T'; left = -ts; right = ts;
  } else if (!wall1 && wall2) {
    mode = 'P'; left = SLOW; right = SLOW;
  } else if (!wall1 && !wall2) {
    mode = 'C'; left = SLOW; right = SLOW * ARC;
  } else {
    float dist, angle;
    if (wall1 && wall2) { dist = (R1 + R2) / 2.0; angle = R1 - R2; }
    else                { dist = R1;              angle = 0; }
    float steer = KP * (TARGET - dist) - KA * angle;
    steer = constrain(steer, -spd * 0.6, spd * 0.6);
    mode = 'W'; left = spd - steer; right = spd + steer;
  }

  // our right motor sometimes stalls, so give it a short kick
  int32_t encNow = readEnc();
  bool kicking = false;
  if (backUntil) {
    if (now < backUntil) kicking = true;
    else { backUntil = 0; stallSince = 0; }
  } else if (abs(outR) >= 90) {
    if (stallSince == 0 || labs(encNow - stallEnc) > 25) { stallSince = now; stallEnc = encNow; }
    else if (now - stallSince > STALL_MS) {
      backUntil = now + KICK_MS; stallCount++; kicking = true;
      if (logging) logFile.printf("# STALL %d at %lu ms: right wheel not turning (out %d,%d) -> kick\n", stallCount, now - runStart, outL, outR);
    }
  } else stallSince = 0;

  step(13);
  limitPair(left, right);
  if (kicking) {
    mode = 'K';
    outL = 0; outR = (right >= 0) ? 255 : -255;
    setMotor(DIR1, PWM1, 0, FLIP_L);
    setMotor(DIR2, PWM2, outR, FLIP_R);
  } else drive(left, right);

  // work out where we are and mark what the lasers see
  step(14);
  updatePose(mode, wasTurning && !turning);
  step(15);
  if (mode == 'W' && wall1 && wall2 && abs(R1 - R2) < 20 && fabs(gRate) < 20) wallFix(R1, R2);
  if (fabs(gRate) < 60) {
    mapRay(Fraw, 80, 0, 0, MAP_RANGE);
    mapRay(R1, 40, -80, -90, MAP_RANGE);
    mapRay(R2r >= 1200 ? 1200 : R2r + R2_OFFSET, -40, -80, -90, MAP_RANGE);
    mapRay(FLr, 70, 60, 45, MAP_RANGE_FL);
    mapRay(FRr, 70, -60, -45, MAP_RANGE);
  }
  M.check = mapCheck();
  step(16);
  if (now - lastMapSave > 15000) { saveMap(runNumber); lastMapSave = now; }
  step(17);

  writeLog(Fraw, F, R1, R2, FLr, FRr, mode, outL, outR, loopMs);

  // back at the start after a full lap -> stop
  if (AUTO_HOME && !turning && M.travel > HOME_MIN_TRAVEL &&
      hypotf(M.x - START_X, M.y - START_Y) < HOME_RADIUS) {
    endRun("HOME (back at start)");
  }
}
