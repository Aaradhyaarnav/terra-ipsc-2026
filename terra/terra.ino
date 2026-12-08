// =====================================================
// TERRA v27b - ARENA DAY version (8 Dec 10:30, auto-stop removed 10:28). Same driving as v26 (tested), plus:
//   0. NO auto-stop at home: the robot keeps driving until you press START (= STOP).
//   1. EVERY tuning value can be changed WITHOUT re-uploading:
//      Serial Monitor (460800, "Newline"), robot waiting (LED on):
//        t                -> list all values
//        set NAME VALUE   -> change one, e.g.  set BASE 140   (saved, survives power-off)
//        reset            -> back to the values written in this file
//   2. Map: defaults set for the REAL 3x3 m arena (auto-home only after 7 m = one full lap),
//      single stray wall cells in the corridor are removed (fewer false walls),
//      and the map can be built from 2 laps (set HOME_MIN_TRAVEL 18000).
// ---- v26 notes ----
// TERRA v26 - v25 + button interrupt removed (7 Dec 22:45)
//   - Since the gyro moved to its own wires: 0 gyro crashes. 
//   - But 12 watchdog resets WHILE WAITING for START (lastStep=button / waitSerial), which is what
//     makes START unreliable. They started with v20's button INTERRUPT: a noisy/long button wire
//     can fire the interrupt thousands of times a second and starve the program. Removed.
//     The button is polled every 5 ms while waiting (any real press is longer than that), and
//     also checked several times while booting, so an early press is still remembered.
//   - Runs 97, 116: log just ends while driving normally, next boot = "power was cut" ->
//     battery / XT60 / switch, not code.
// ---- v25 notes ----
// TERRA v25 - v24 + fewer gyro reads (7 Dec 19:40)
//   - Runs 93-96: 2 more CRASHES inside gyro reads (lastStep=gyro3), MPU still on the shared bus.
//     Each crash = robot stops, restarts ~2.5 s later and continues ("stops in the middle").
//   - v25: gyro read only ONCE per loop while driving straight (twice while turning) -> about
//     half the gyro traffic -> about half the crashes. Moving the MPU to GPIO 23/27 is still the
//     real fix (v24+ finds it there by itself).
// ---- v24 notes ----
// TERRA v24 - v23 + optional separate I2C bus for the gyro (7 Dec 19:20)
//   - Runs 85-91: still 1 CRASH inside a gyro read (lastStep=gyro1) in a 47 s run.
//   - v24: if the MPU6050's SDA is moved to GPIO 23 and SCL to GPIO 27, the gyro gets its OWN
//     I2C bus (Wire1), away from the 5 lasers and the mux. The code finds it by itself at
//     power-on; if it is still on 21/22 it works exactly like before. boots.txt shows "mpuBus=".
// ---- v23 notes ----
// TERRA v23 - v22 + front laser rescue (7 Dec 18:50)
//   - Runs 80 and 84: the FRONT laser timed out on EVERY reading from the very start
//     (196 and 891 timeouts), while R1, R2, FL, FR had 0. It passed its check at power-on,
//     then stopped measuring = the sensor got reset (power blip on its wires) or is loose.
//   - v23: if F fails 8 times in a row it is re-started (max every 1.5 s), logged "# F REINIT".
//     While F is dead, the front distance is taken from FL (45 deg) so it still turns at walls.
// ---- v22 notes ----
// TERRA v22 - v21 + fixes from runs 73-79 (7 Dec 18:40)
//   - "Went mad": runs 78/79 started with NO wall on the right (R1 = R2 = 1200) -> mode C
//     (curve right) forever -> the robot circled on the spot. Now, until it has found a wall,
//     it drives STRAIGHT (mode S) until a wall is on the right or in front, then follows it.
//   - START needing several presses: 2 watchdog resets with lastStep=beginRun (start-up of the
//     run, flash file writes, took > 2 s). The watchdog is now OFF while a run starts/stops.
// ---- v21 notes ----
// TERRA v21 - v20 + fixes from 17:40 logs (7 Dec 17:50)
//   - The "lastStep=waitSerial" watchdog resets happen when the USB is plugged in: Terra Link asks
//     for logs, and the robot scanned ~150 old files on its flash, which took > 2 s -> reset.
//     Fixed: run number kept in /lastrun.txt (no scan), old runs/maps are DELETED from the robot
//     after Terra Link has saved them on the PC, watchdog fed during file work.
//   - Run 72: right wheel not turning 13 times (STALL 1-13) = right motor dead (hardware).
//   - Diagnostics: WAIT line shows the START button (UP/DOWN) and how many presses it has seen.
//     Type "m" in the Serial Monitor (wheels in the air!) = motor test with encoder counts.
//   - Gyro bias accepted 80..160 only (run 72 used 186.9 = wrong).
// ---- v20 notes ----
// TERRA v20 - v19 + START button fix #3 (7 Dec 17:40)
//   - v19 bug: when the gyro gave a strange value at power-on (259, 974), setup re-measured
//     4 times = 6 s before "ready", and START presses in that time were ignored.
//   - v20: the START button is caught by a hardware interrupt at ANY time (also while booting
//     or busy). A press is never lost: it is used as soon as the robot is ready.
//   - Power-on and START gyro checks are ONE quick measurement each (no retries). If the value
//     is strange it uses the power-on value, else 115 (this MPU's normal value).
//   - Boot is ~2 s again. After you press START the LED blinks fast for ~1 s = press accepted.
// ---- v19 notes ----
// TERRA v19 - v18 + START button fix #2 (7 Dec 17:25)
//   - boots.txt 15:26-15:51: SIX watchdog resets, ALL with lastStep=waitSerial = the robot froze
//     WHILE WAITING, inside the 0.3 s laser read (I2C). Each freeze -> 3 s reset -> START lost.
//     The I2C driver sometimes freezes or crashes (earlier: gyro reads); can't be fixed in a day.
//   - v19: while waiting there is NO I2C AT ALL (no lasers, no gyro). Only the button + USB.
//     Nothing can freeze, so START always works. (Type "s" in Serial Monitor to see sensors once.)
//   - If a freeze/crash happens right AFTER pressing START (gyro check), the robot remembers the
//     press in RTC memory and starts the run by itself after the reset.
//   - Motor safety: if the main loop freezes during a run, a separate timer stops both motors
//     after 0.5 s (no more driving blind into walls), and the watchdog resets after 2 s -> resume.
//   - Gyro bias must be 60..200 (this MPU is always ~100-140; run 70 accepted 509.7 -> map ruined).
// ---- v18 notes ----
// TERRA v18 - v17 + START button fix (7 Dec 15:15)
//   - Runs 66-68 were still v16 (BASE 170 / SLOW 140 typed into an old Arduino tab) - v17 was
//     never uploaded. boots.txt again: CRASH lastStep=gyro2 while the robot was just WAITING,
//     and a watchdog reset. A crash/reset takes ~3 s, and START presses during it are lost
//     -> "START is random".
//   - v18: while WAITING the gyro is NOT read at all, and the lasers only every 0.3 s (for the
//     Serial print). Almost no I2C traffic while waiting -> it can't crash while you press START.
//   - Blue LED: OFF while starting up, ON = ready (press START now), OFF = running.
// ---- v17 notes ----
// TERRA v17 - v16 + fixes from runs 54-65 (7 Dec 14:30)
//   - The breadcrumbs found it: EVERY crash (8 of 8) happened while reading the GYRO over I2C
//     (lastStep=gyro1/gyro2/gyro3). Crashes got much more frequent through the day + 1 BROWNOUT
//     + right motor stalling 10x in run 62 -> battery voltage dropping (charge it!) makes the
//     I2C bus noisy and the I2C driver crashes.
//   - v17 cuts I2C traffic: gyro read 2x per loop (was 3x), FR read every 3rd loop (only used
//     for bumps + map). Less traffic = fewer chances to crash.
//   - Gyro bias can never be 0 any more (run 64 had bias=0 -> heading drifted ~1.8 deg/s):
//     START retries until it gets a steady value; last resort = 115 (this MPU's usual value).
//   - If the MPU was not found at power-on (boots.txt "mpu=NO"), START searches for it again
//     with the watchdog fed, so it can't reset the robot instead of starting.
// ---- v16 notes ----
// TERRA v16 - v15 + fixes from runs 51-53 (7 Dec 14:00)
//   - Runs 51 and 52 stopped in the middle with NO end line, and boots.txt shows 2 watchdog
//     resets, but the robot did NOT resume (the "run active" file was not seen after reset).
//     -> the "run active" flag is now ALSO kept in RTC memory (survives any reset except power-off),
//        so after a freeze it continues by itself.
//   - To find WHERE it freezes: every step of the loop writes a "breadcrumb" to RTC memory;
//     after a watchdog reset the last step is written to boots.txt (e.g. "lastStep=readFL").
//   - I2C made harder to freeze: Wire timeout 25 ms, laser timeout 60 ms; if F, R1 and R2 all
//     fail 3 loops in a row, the I2C bus is restarted.
//   - Watchdog 3 s (was 4).
// ---- v15 notes ----
// TERRA v15 - v14 + fixes from runs 49-50 (7 Dec 13:54)
//   - v14's FR trigger was WRONG: FR reads ~100-110 mm while simply following the wall, so
//     run 50 started 11 of 14 turns too early (front still 300-650 mm away) and stopped them
//     at ~36 deg ("parallel") -> zig-zag. Now FR only triggers a turn below 50 mm (real bump).
//   - "Parallel" early turn end now needs >= 55 deg and R1/R2 within 15 mm.
//   - v14's stuck-wheel BACK-UP made it worse when the right motor cuts out (only the left
//     wheel reversed -> robot pivots). Now: no back-up; the right motor gets a short full-power
//     kick (left wheel stopped) and the event is logged.
//   - Gyro at power-on: MPU is reset first and given time to settle (bootBias was 4118, -3120).
//   - Heading wrap made safe against huge values.
// ---- v14 notes ----
// TERRA v14 - v13 + fixes from runs 42-48 (7 Dec 12:55)
//   A. START button "sometimes doesn't start": the gyro check at START could take > 2.5 s
//      (3 measurements, or slow MPU reads) -> my own loop watchdog reset the ESP32 before the
//      run began (boots.txt: WATCHDOG_TASK right after a START press, run47 = empty file).
//      Fixed: watchdog is fed during the START checks, limit 4 s, gyro checks are shorter.
//   B. Bad gyro values at power-on (bias -1420, 2293, 3150 instead of ~115): rejected now
//      (must be steady and < 600), measured again; START uses a sane value.
//   C. Front-right corner hitting walls (FR down to 30 mm): FR < 110 mm now also starts a turn,
//      and a turn may only end when FR is clear too.
//   D. Smarter turn end: stops as soon as the robot is parallel to the new right wall
//      (after >= 35 deg) instead of always 75 deg -> no more 90 deg turns after a 45 deg bump.
//   E. Wheel stuck (right encoder not moving while motor is on, 0.5 s): backs up 0.35 s
//      and carries on. (If the right motor itself is dead, this can't fix it: check wires.)
// ---- v13 notes ----
// TERRA v13 - v12 + fixes from runs 35-38 (7 Dec, hostel test arena)
// What the v12 logs showed:
//   - 3 resets (WATCHDOG_TASK x2, CRASH x1) came back as soon as the encoder INTERRUPT was added
//     (same as v6-v8, which also had encoder interrupts; v9-v11 had none and never reset).
//   - Gyro bias at START was sometimes wrong (-172 / 212 instead of ~115) -> heading drifted.
//   - Map heading was off by ~20 deg, so the "snap to 90" and the drift fix never switched on.
//   - FL gives fake ~100 mm readings every few rows -> false wall cells on the map.
//   - Spin turns overshoot (gyro 83 deg + coasting), then the robot swerves hard right.
// v13 fixes:
//   1. Encoder counted by the ESP32's hardware pulse counter (PCNT) - NO interrupt at all.
//   2. Own watchdog on the main loop (2.5 s): if the code ever hangs, it resets + resumes
//      quickly instead of driving blind.
//   3. Gyro bias: calibrated at power-on AND at START; if they disagree, a 3rd check decides.
//   4. Heading snap / drift fix now work up to 30 deg off (was 12-15).
//   5. FL readings under 150 mm are ignored for the map. Track width fixed at 145 mm.
//   6. TURN_DEG 75 (was 82) and softer steering (max 60%) -> less overshoot and swerving.
//   7. Map fill made robust (tested in a simulation of the REAL 3x3 m arena): gaps in the
//      inner-square outline no longer stop it being filled; outer-wall hits near the grid
//      edge are not drawn as walls.
// Everything else (map, auto-home 3 m, auto-resume, logs, Terra Link) is the same as v12.
// Board: esp32 -> ESP32 Dev Module (NOT bluepad32). Serial 460800.
// =====================================================
#include <Wire.h>
#include <WiFi.h>
#include <VL53L0X.h>
#include <LittleFS.h>
#include "esp_system.h"
#include "esp_idf_version.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#if ESP_IDF_VERSION_MAJOR >= 5
#include "driver/pulse_cnt.h"
#else
#include "driver/pcnt.h"
#endif
#include <math.h>

// ---------- pins ----------
const int DIR1 = 26, PWM1 = 25;   // left motor  (M1)
const int DIR2 = 32, PWM2 = 33;   // right motor (M2)
const int START_BTN = 15;          // button -> GND
const int LED = 2;
#define MUX_ADDR 0x70

// ---------- motor direction ----------
bool FLIP_L = true;
bool FLIP_R = true;

// =====================================================================
// TUNING  (all of these can also be changed live: "set NAME VALUE" in the Serial Monitor)
// =====================================================================
// --- driving ---
int   BASE        = 150;   // speed on straights. Lower (130) = smoother + better map, higher = faster
int   SLOW        = 110;   // speed near the front wall, at wall ends and corners
int   SLOW_START  = 450;   // mm: start slowing down when the front wall is closer than this
int   TARGET      = 110;   // mm from RIGHT wall. Touching walls? raise to 130
float KP          = 0.8;   // pull to TARGET distance
float KA          = 1.5;   // keep parallel (R1 - R2)
int   R2_OFFSET   = 30;    // R2 reads ~30 mm less than R1 when parallel
int   FRONT_STOP  = 170;   // mm: wall ahead -> spin LEFT. Hits front walls? raise to 200
int   FRONT_CLEAR = 300;   // mm: keep spinning until front is clearer than this
int   FR_STOP     = 50;    // mm: front-right corner touching a wall -> turn left too (normal FR is ~100-150)
int   FR_CLEAR    = 80;    // mm: a turn can only end when FR is at least this
float PAR_MIN_DEG = 55;    // a turn may end early (parallel to new right wall) after this
int   PAR_TOL     = 15;    // mm: R1 and R2 within this = parallel
unsigned long STALL_MS = 500;   // right wheel not turning this long while driven -> back up
unsigned long KICK_MS  = 200;   // right motor full-power kick when it seems stuck
unsigned long MIN_TURN_MS = 250;
unsigned long MAX_TURN_MS = 2500;
int   NO_WALL     = 300;   // mm: more = no wall on right
int   TURN        = 120;   // spin speed
int   TURN_SLOW   = 95;    // spin speed for the last part of a turn (less overshoot)
float TURN_DEG    = 75;    // a turn may finish only after this many degrees (gyro). Under-turns? raise to 80
float TURN_MAX_DEG = 200;  // safety
float ARC         = 0.30;  // right wheel share when curving RIGHT
int   RAMP        = 35;    // max PWM change per loop (~32 ms) -> 0 to 150 in ~0.15 s

// --- map + home ---
bool  AUTO_HOME     = false;  // auto-stop at home is OFF (team presses STOP at the X). Not changeable live.
float HOME_MIN_TRAVEL = 7000; // mm driven before it may stop at home. Real arena lap ~10 m.
                              //   7000 = stop after 1 lap. 18000 = 2 laps (better map, more time).
                              //   Small test arena: 3000.
float HOME_RADIUS   = 250;    // mm from the start point that counts as "home". Misses home? 350
float MM_PER_TICK   = 0.0992; // right encoder (measured 5 Dec)
float TRACK_START   = 145;    // mm between wheels (fixed; only logged as measured)
float START_X = 150, START_Y = 150, START_H = 0;   // centre of start spot, facing EAST
const int MAP_N = 30;         // 30 x 30 cells of 100 mm
int   MAP_HIT = 3;            // a laser hit adds this to the cell
int   MAP_MISS = 1;           // a beam passing through takes this off
int   MAP_WALL_AT = 5;        // cell is WALL at this score (2 hits). Too many false walls? 8
int   MAP_FREE_AT = -2;       // cell is FREE at this score
int   MAP_DESPECKLE = 1;      // 1 = remove single wall cells with no wall neighbour (noise)
int   MAP_RANGE    = 900;     // trust laser hits closer than this (mm)
int   MAP_RANGE_FL = 1000;    // FL looks across the corridor at the inner square
int   FL_MIN       = 150;     // FL readings below this are fake (holder edge) -> ignored
int   MAP_FREE_FAR = 400;     // nothing seen -> mark free only this far
float ARENA = 3000;           // arena inside size (rulebook)
int   UNSEEN_FILL = 20;        // never-seen closed area at least this many cells -> solid (inner square = 196)
float EDGE_SKIP = 80;          // mm: hits closer than this to the arena edge = outer wall
float WALL_FIX_TOL = 250;     // mm: a parallel wall this close to the outer wall line IS the outer wall (fixes position drift)

// ---------- logging ----------
const unsigned long LOG_EVERY_MS = 100;
File logFile;
bool logging = false;
int runNumber = 0;
unsigned long runStart = 0, lastLog = 0, lastFlush = 0, lastSpace = 0;

// ---------- sensors ----------
const int CH_F = 0, CH_FL = 1, CH_FR = 2, CH_R1 = 5, CH_R2 = 6;
VL53L0X sF, sR1, sR2, sFL, sFR;
int toF = 0, toR1 = 0, toR2 = 0, toFL = 0, toFR = 0;
bool okFL = false, okFR = false;     // optional, map only
int  rowFL = 0, rowFR = 0;           // timeouts in a row
int hF[3] = {1200, 1200, 1200};    // last 3 front readings

bool running = false;
bool turning = false;
unsigned long turnStart = 0;

// ---------- reset info ----------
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
bool resetWasAccident(int r) {     // a reset we did NOT ask for -> resume the run
  return r == ESP_RST_BROWNOUT || r == ESP_RST_PANIC || r == ESP_RST_INT_WDT ||
         r == ESP_RST_TASK_WDT || r == ESP_RST_WDT;
}

void muxSelect(uint8_t ch);

// ---------- right encoder: hardware pulse counter (no interrupts) ----------
// Same counting as before: every change of A, +1 if A == B, else -1 (0.0992 mm per count).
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
  fc.max_glitch_ns = 1000;                       // ignore spikes shorter than 1 us
  pcnt_unit_set_glitch_filter(pcntUnit, &fc);
  pcnt_chan_config_t cc = {};
  cc.edge_gpio_num = ENC_RA; cc.level_gpio_num = ENC_RB;
  pcnt_channel_handle_t ch = NULL;
  if (pcnt_new_channel(pcntUnit, &cc, &ch) != ESP_OK) return;
  // A rises: +1 if B high, -1 if B low.  A falls: -1 if B high, +1 if B low.  (= "A == B -> +1")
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

// ---------- motor safety: loop frozen during a run -> motors off ----------
volatile unsigned long loopAliveMs = 0;
volatile bool safetyStopped = false;
void motorSafety(void*) {
  if (running && millis() - loopAliveMs > 500) {
    analogWrite(PWM1, 0); analogWrite(PWM2, 0);
    safetyStopped = true;
  }
}

// ---------- loop watchdog: a hang -> reset in 4 s -> auto-resume ----------
bool wdtOn = false;
void startLoopWdt() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = 2000; cfg.idle_core_mask = 0; cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(2, true);
#endif
  if (esp_task_wdt_add(NULL) == ESP_OK) wdtOn = true;
}
void feedWdt() { if (wdtOn) esp_task_wdt_reset(); loopAliveMs = millis(); }

// ---------- map state (RTC memory: survives a reset, not a power-off) ----------
#define MAP_MAGIC 0x7E44A12Bu
struct MapState {
  uint32_t magic;
  int32_t  mapRun;        // run number the map belongs to
  float    x, y, h;       // pose: mm, mm, degrees (0 = east, 90 = north), h not wrapped
  float    travel;        // mm driven
  float    track;         // wheel distance (mm)
  float    encSign;       // +1 / -1
  int8_t   lo[30][30];    // log-odds per cell, [y][x], y = 0 bottom
  uint8_t  vis[30][30];   // robot has been in this cell
  uint32_t check;
};
RTC_NOINIT_ATTR MapState M;
RTC_NOINIT_ATTR uint32_t rtcActive;
RTC_NOINIT_ATTR uint32_t rtcStartReq;    // START pressed, run not set up yet
#define START_MAGIC 0x5A7A27EDu      // 0xAC71E000 + run number while a run is going on
RTC_NOINIT_ATTR uint32_t crumb;          // last loop step (for finding freezes)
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
float   turnSumR = 0, turnSumH = 0;   // for measuring track width during a spin
float   trackMeas = 0;
long    signAcc = 0; bool signKnown = false;
unsigned long lastMapSave = 0;
uint8_t finalMap[30][30];             // 0 unknown, 1 free, 2 wall (what is shown)

// ---------- gyro ----------
#define MPU 0x68
bool mpuOk = false;
float gBias = 115, gRate = 0, turnAngle = 0;   // 115 = this MPU's usual bias (fallback only)
unsigned long lastGyroUs = 0;

TwoWire *mpuBus = &Wire;            // Wire1 (GPIO 23 SDA / 27 SCL) if the MPU is wired there
bool mpuOwnBus = false;
bool mpuWrite(uint8_t reg, uint8_t v) {
  mpuBus->beginTransmission(MPU); mpuBus->write(reg); mpuBus->write(v);
  return mpuBus->endTransmission() == 0;
}
bool mpuGz(int16_t &gz) {
  mpuBus->beginTransmission(MPU); mpuBus->write(0x47);
  if (mpuBus->endTransmission(true) != 0) return false;     // stop, then read (diag: 0 failures)
  if (mpuBus->requestFrom((uint8_t)MPU, (uint8_t)2) != 2) return false;
  uint8_t hi = mpuBus->read();
  uint8_t lo = mpuBus->read();
  gz = (int16_t)((hi << 8) | lo);
  return true;
}
float bootBias = 0; bool bootBiasOk = false;
void feedWdt();

// average of ~100 readings; ok only if the robot was STILL (small spread) and the value is sane
float measureBias(bool &ok) {
  long sum = 0; int n = 0; int16_t mn = 32767, mx = -32768;
  for (int i = 0; i < 100; i++) {
    int16_t g;
    if (mpuGz(g)) { sum += g; n++; if (g < mn) mn = g; if (g > mx) mx = g; }
    delay(2);
    if ((i & 15) == 0) feedWdt();
  }
  float b = n > 0 ? (float)sum / n : 0;
  ok = n > 40 && (mx - mn) < 700 && b > 80 && b < 160;   // this MPU: always ~100-140 when still
  return b;
}
// at START: robot may still be wobbling from the button press -> cross-check with power-on value
void calibrateGyro() {
  if (!mpuOk) return;
  bool ok; float b = measureBias(ok);                 // ONE quick check (~0.3 s), no retries
  if (ok && bootBiasOk && fabs(b - bootBias) > 40) b = (b + bootBias) / 2;
  if (ok) gBias = b;
  else if (bootBiasOk) gBias = bootBias;               // START reading was bad -> power-on value
  // else keep the last value (starts at 115)
  lastGyroUs = micros();
}
int gyroTries = 5;
void findMpuBus() {                   // own bus on 23/27 if wired there, else the main bus
  static bool done = false;
  if (done) return;
  done = true;
  Wire1.begin(23, 27);
  Wire1.setClock(100000);
  Wire1.setTimeOut(25);
  Wire1.beginTransmission(MPU);
  if (Wire1.endTransmission() == 0) { mpuBus = &Wire1; mpuOwnBus = true; }
  else { Wire1.end(); mpuBus = &Wire; }
}
void initGyro() {
  findMpuBus();
  for (int i = 0; i < gyroTries && !mpuOk; i++) {
    feedWdt();
    if (!mpuOwnBus) muxSelect(7);        // empty mux channel: only main-bus devices answer
    if (!bootBiasOk) { mpuWrite(0x6B, 0x80); delay(150); }   // full reset first (power-on junk)
    if (mpuWrite(0x6B, 0x01)) {                      // wake, clock = gyro X (more stable)
      delay(100);
      mpuWrite(0x1B, 0x08);              // +-500 deg/s
      mpuWrite(0x1A, 0x03);              // filter ~44 Hz
      int16_t g;
      if (mpuGz(g)) mpuOk = true;
    }
    if (!mpuOk) delay(200);
  }
  if (mpuOk && !bootBiasOk) {                       // power-on: one quick check, no retries
    feedWdt(); delay(300); feedWdt();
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
  gRate = (g - gBias) / 65.5;            // deg/s (+ = turning LEFT)
  if (turning) turnAngle += fabs(gRate) * dt;
  if (running) M.h += gRate * dt;        // heading for the map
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

// timeout or garbage (< 30 mm) -> keep the last good value
int readSensor(VL53L0X &s, int ch, int &toCount, int last) {
  muxSelect(ch);
  int d = s.readRangeContinuousMillimeters();
  if (s.timeoutOccurred()) { toCount++; return last; }
  if (d < 30) return last;
  if (d > 1200) d = 1200;
  return d;
}

// optional laser (map only): gives up after 6 timeouts in a row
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

int median3(int a, int b, int c) {
  return max(min(a, b), min(max(a, b), c));
}

// ---------- motors ----------
int outL = 0, outR = 0;            // what the motors are really getting now

void setMotor(int dirPin, int pwmPin, int speed, bool flip) {
  if (flip) speed = -speed;
  digitalWrite(dirPin, speed >= 0 ? HIGH : LOW);
  analogWrite(pwmPin, constrain(abs(speed), 0, 255));
}

// move 'cur' toward 'want' by at most RAMP; never jump across 0 in one step
int rampTo(int cur, int want) {
  if ((cur > 0 && want < 0) || (cur < 0 && want > 0)) want = 0;   // reverse = stop first
  if (want > cur + RAMP) return cur + RAMP;
  if (want < cur - RAMP) return cur - RAMP;
  return want;
}

void drive(int left, int right) {          // ramped (used while running)
  outL = rampTo(outL, left);
  outR = rampTo(outR, right);
  setMotor(DIR1, PWM1, outL, FLIP_L);
  setMotor(DIR2, PWM2, outR, FLIP_R);
}

void stopMotors() {                        // instant stop (STOP button, waiting)
  outL = outR = 0;
  setMotor(DIR1, PWM1, 0, FLIP_L);
  setMotor(DIR2, PWM2, 0, FLIP_R);
}

void limitPair(int &l, int &r) {
  int m = max(abs(l), abs(r));
  if (m > 255) { l = (long)l * 255 / m; r = (long)r * 255 / m; }
}

// ---------- "a run is going on" flag (survives a reset) ----------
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

// =====================================================
// MAP
// =====================================================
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

// heading used for the map: snapped to 0/90/180/270 when close (arena walls are straight)
float mapHeading() {
  float h = wrap360(M.h);
  float snap = roundf(h / 90.0f) * 90.0f;
  if (fabs(h - snap) < 20) h = snap;
  return wrap360(h);
}

void updatePose(char mode, bool turnJustEnded) {
  int32_t e = readEnc();
  int32_t de = e - prevEnc; prevEnc = e;
  float dH = M.h - prevH; prevH = M.h;           // degrees turned since last loop

  // encoder direction check (once): driving forward must count up
  if (!signKnown && mode == 'W' && outR > 60) {
    signAcc += de;
    if (labs(signAcc) > 500) { M.encSign = signAcc > 0 ? 1 : -1; signKnown = true; }
  }
  float dR = de * M.encSign * MM_PER_TICK;

  float d;
  if (mode == 'T') {                              // spin on the spot: centre doesn't move
    d = 0;
    turnSumR += dR; turnSumH += dH;
  } else {
    d = dR - (dH * DEG_TO_RAD) * M.track / 2.0f;  // right wheel -> robot centre
  }
  if (turnJustEnded) {                            // measure track width from the spin
    float th = fabs(turnSumH) * DEG_TO_RAD;
    if (th > 1.0) {
      float b = 2.0f * fabs(turnSumR) / th;
      if (b > 70 && b < 300) trackMeas = b;          // logged only (ramped turns aren't pure spins)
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
  addCell(M.x, M.y, -MAP_MISS);                   // where the robot is, is free
}

// driving parallel to a wall: fix heading drift, and position if it is the outer wall
void wallFix(int R1, int R2) {
  float h = wrap360(M.h);
  float snap = roundf(h / 90.0f) * 90.0f;
  float err = snap - h;
  if (fabs(err) > 30) return;                     // not lined up with the arena
  M.h += 0.05f * err;

  float dw = (R1 + R2) / 2.0f + 80;               // robot centre -> right wall
  int q = ((int)snap / 90) % 4;
  if (q == 0) {        // facing east, wall on the right = south wall (y = 0)
    if (fabs((M.y - dw) - 0) < WALL_FIX_TOL) M.y += 0.2f * (dw - M.y);
  } else if (q == 1) { // facing north, right = east wall (x = ARENA)
    if (fabs((M.x + dw) - ARENA) < WALL_FIX_TOL) M.x += 0.2f * ((ARENA - dw) - M.x);
  } else if (q == 2) { // facing west, right = north wall (y = ARENA)
    if (fabs((M.y + dw) - ARENA) < WALL_FIX_TOL) M.y += 0.2f * ((ARENA - dw) - M.y);
  } else {             // facing south, right = west wall (x = 0)
    if (fabs((M.x - dw) - 0) < WALL_FIX_TOL) M.x += 0.2f * (dw - M.x);
  }
}

// one laser beam: free cells along it, wall cell where it hits
void mapRay(int dist, float offF, float offL, float angDeg, int maxRange) {
  if (dist < 30) return;                          // bad reading / sensor off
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
    float hx = sx + ca * (dist + 30), hy = sy + sa * (dist + 30);     // just inside the wall
    // the outer arena walls are OUTSIDE the 30x30 grid -> a hit this close to the edge is the
    // outer wall seen with a small position error, not a wall cell
    if (hx > EDGE_SKIP && hy > EDGE_SKIP && hx < ARENA - EDGE_SKIP && hy < ARENA - EDGE_SKIP)
      addCell(hx, hy, MAP_HIT);
  }
}

// what is shown: walls / free, plus closed areas the robot can't reach filled as wall.
// The inner square is ~90% of all wall cells, but the lasers only see its outline and the
// outline has gaps (corners, noise). So: walls are made 1 cell thicker ONLY to block the
// flood (closes gaps up to 2 cells, also at corners), the flood starts from every cell the
// robot drove through, and a closed area it can't reach is filled if the lasers never saw
// inside it (a real solid block has no "free" readings inside; a corridor does).
uint8_t barrier[30][30], reach[30][30];
void buildFinalMap() {
  static uint8_t seen[30][30];
  static uint8_t qx[900], qy[900];
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      int v = M.lo[y][x];
      finalMap[y][x] = v >= MAP_WALL_AT ? 2 : ((v <= MAP_FREE_AT || M.vis[y][x]) ? 1 : 0);
      if (M.vis[y][x]) finalMap[y][x] = 1;        // the robot was here -> not a wall
    }
  // barrier = walls grown by 1 cell (8 neighbours), never on cells the robot drove through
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
  // flood from every cell the robot visited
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
  // closed, unreached areas -> solid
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
      if (!edge && tail >= UNSEEN_FILL && freeSeen * 10 <= tail * 3)    // big, <= 30% seen as free
        for (int i = 0; i < tail; i++) fill[qy[i]][qx[i]] = 1;
    }
  // big areas the lasers NEVER saw (no free, no wall reading) that don't touch the arena edge:
  // that is the inside of a solid block (e.g. the inner square behind an obstacle's "shadow",
  // where the outline has a big gap). Corridors are always seen as free, so they never count.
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

  // fill the area, plus the barrier ring cells touching it (they close the gaps in the outline)
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      if (fill[y][x]) { if (M.lo[y][x] > MAP_FREE_AT) finalMap[y][x] = 2; continue; }
      if (!barrier[y][x] || finalMap[y][x] == 2 || finalMap[y][x] == 1) continue;   // never over a "free" cell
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

// remove lonely wall cells (no wall in the 8 cells around) - those are laser noise; real walls
// in this arena are at least 4 cells long (obstacles 400 mm, inner square 1400 mm)
void despeckle() {
  if (!MAP_DESPECKLE) return;
  static uint8_t g[30][30];
  memcpy(g, finalMap, sizeof(g));
  for (int y = 0; y < MAP_N; y++)
    for (int x = 0; x < MAP_N; x++) {
      if (g[y][x] != 2) continue;
      int n = 0;
      for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
          if (!dx && !dy) continue;
          int nx = x + dx, ny = y + dy;
          if (nx >= 0 && ny >= 0 && nx < MAP_N && ny < MAP_N && g[ny][nx] == 2) n++;
        }
      if (n == 0) finalMap[y][x] = 1;
    }
}

// map file: "MAP1", N, then N*N cells (row 0 = bottom): 0 unknown, 1 free, 2 wall
void saveMap(int run) {
  if (run <= 0) return;
  feedWdt();
  buildFinalMap();
  despeckle();
  feedWdt();
  File f = LittleFS.open("/map" + String(run) + ".bin", "w");
  if (!f) return;
  uint8_t head[5] = {'M', 'A', 'P', '1', (uint8_t)MAP_N};
  f.write(head, 5);
  for (int y = 0; y < MAP_N; y++) f.write(finalMap[y], MAP_N);
  f.close();
}

// ---------- log files ----------
void feedWdt();
int nextRunNumber() {
  File c = LittleFS.open("/lastrun.txt", "r");      // fast: one small file, no folder scan
  if (c) { int n = c.readString().toInt(); c.close(); if (n > 0) return n + 1; }
  int maxN = 0;                                      // first time only: scan the folder
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) {
    feedWdt();
    String n = f.name();
    if (n.startsWith("/")) n = n.substring(1);
    if (n.startsWith("run") && n.endsWith(".csv")) {
      int k = n.substring(3, n.length() - 4).toInt();
      if (k > maxN) maxN = k;
    }
    f = root.openNextFile();
  }
  File w = LittleFS.open("/lastrun.txt", "w");
  if (w) { w.printf("%d", maxN); w.close(); }
  return maxN + 1;
}

bool flashLow() {
  return LittleFS.totalBytes() - LittleFS.usedBytes() < 40000;
}

void bootLog(const String &line) {
  Serial.println(line);
  File f = LittleFS.open("/boots.txt", "a");
  if (!f) return;
  if (f.size() > 6000) {                 // keep it small: start again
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
  { File w = LittleFS.open("/lastrun.txt", "w"); if (w) { w.printf("%d", runNumber); w.close(); } }
  logFile = LittleFS.open("/run" + String(runNumber) + ".csv", "w");
  if (!logFile) { logging = false; return; }
  logging = true;
  if (resumed) logFile.printf("# RESUMED after reset: %s  map=%s run%d  pose=%.0f,%.0f,%.0f\n",
                              reasonName(bootReason), mapValid(M.mapRun) ? "KEPT" : "LOST", (int)M.mapRun, M.x, M.y, M.h);
  logFile.printf("# run %d v27b FR_STOP=%d PAR=%.0f/%d FL=%s FR=%s mpu=%s bootBias=%.1f bias=%.1f BASE=%d SLOW=%d SLOW_START=%d TARGET=%d KP=%.2f KA=%.2f R2_OFFSET=%d FRONT_STOP=%d FRONT_CLEAR=%d NO_WALL=%d TURN=%d ARC=%.2f RAMP=%d\n",
                 runNumber, FR_STOP, PAR_MIN_DEG, PAR_TOL, okFL ? "OK" : "OFF", okFR ? "OK" : "OFF", mpuOk ? "OK" : "NO", bootBias, gBias, BASE, SLOW, SLOW_START, TARGET, KP, KA, R2_OFFSET, FRONT_STOP, FRONT_CLEAR, NO_WALL, TURN, ARC, RAMP);
  logFile.printf("# map: HIT=%d MISS=%d WALL_AT=%d FREE_AT=%d DESPECKLE=%d RANGE=%d RANGE_FL=%d FL_MIN=%d UNSEEN_FILL=%d HOME_MIN=%.0f HOME_R=%.0f TURN_DEG=%.0f\n",
                 MAP_HIT, MAP_MISS, MAP_WALL_AT, MAP_FREE_AT, MAP_DESPECKLE, MAP_RANGE, MAP_RANGE_FL, FL_MIN, UNSEEN_FILL, HOME_MIN_TRAVEL, HOME_RADIUS, TURN_DEG);
  logFile.println("ms,Fraw,F,R1,R2,FL,FR,mode,left,right,toF,toR1,toR2,loopMs,gyroRate,turnAngle,x,y,h,enc,trackMeas");
  logFile.flush();
  lastSpace = millis();
}

void writeLog(int Fraw, int F, int R1, int R2, int FL, int FR, char mode, int left, int right, int loopMs) {
  // gyro values come from globals; left/right = what the motors REALLY got (after ramp)
  if (!logging) return;
  unsigned long now = millis();
  if (now - lastLog < LOG_EVERY_MS) return;
  lastLog = now;
  logFile.printf("%lu,%d,%d,%d,%d,%d,%d,%c,%d,%d,%d,%d,%d,%d,%.0f,%.0f,%.0f,%.0f,%.0f,%ld,%.0f\n",
                 now - runStart, Fraw, F, R1, R2, FL, FR, mode, left, right, toF, toR1, toR2, loopMs, gRate, turnAngle,
                 M.x, M.y, wrap360(M.h), (long)readEnc(), trackMeas);
  if (now - lastFlush > 500) { logFile.flush(); lastFlush = now; }
  if (now - lastSpace > 5000) {          // checking flash space is SLOW -> only every 5 s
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

// ---------- send logs to the PC (Terra Link) ----------
int readExported() {
  File f = LittleFS.open("/exported.txt", "r");
  if (!f) return 0;
  int n = f.readString().toInt();
  f.close();
  return n;
}

const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
void sendBin(const String &path) {               // binary file -> base64 lines (@B), for the map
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
  Serial.printf("\n@HELLO TERRA fw=v27b runs_last=%d from=%d\n", last, from);
  for (int n = from; n <= last; n++) {
    String path = "/run" + String(n) + ".csv";
    if (LittleFS.exists(path)) sendFile(path);
    String mp = "/map" + String(n) + ".bin";
    if (LittleFS.exists(mp)) sendBin(mp);
  }
  if (LittleFS.exists("/boots.txt")) sendFile("/boots.txt");
  Serial.printf("@DONE last=%d\n", last);
}

bool sensorPrintReq = false;
bool motorTestReq = false;
char cmd[48];
int cmdLen = 0;

// ---------- live tuning: "t", "set NAME VALUE", "reset" ----------
struct TuneI { const char* n; int* v; };
struct TuneF { const char* n; float* v; };
TuneI TI[] = { {"BASE",&BASE},{"SLOW",&SLOW},{"SLOW_START",&SLOW_START},{"TARGET",&TARGET},{"R2_OFFSET",&R2_OFFSET},
  {"FRONT_STOP",&FRONT_STOP},{"FRONT_CLEAR",&FRONT_CLEAR},{"FR_STOP",&FR_STOP},{"FR_CLEAR",&FR_CLEAR},{"PAR_TOL",&PAR_TOL},
  {"NO_WALL",&NO_WALL},{"TURN",&TURN},{"TURN_SLOW",&TURN_SLOW},{"RAMP",&RAMP},
  {"MAP_HIT",&MAP_HIT},{"MAP_MISS",&MAP_MISS},{"MAP_WALL_AT",&MAP_WALL_AT},{"MAP_FREE_AT",&MAP_FREE_AT},
  {"MAP_DESPECKLE",&MAP_DESPECKLE},{"MAP_RANGE",&MAP_RANGE},{"MAP_RANGE_FL",&MAP_RANGE_FL},{"FL_MIN",&FL_MIN},
  {"MAP_FREE_FAR",&MAP_FREE_FAR},{"UNSEEN_FILL",&UNSEEN_FILL} };
TuneF TF[] = { {"KP",&KP},{"KA",&KA},{"PAR_MIN_DEG",&PAR_MIN_DEG},{"TURN_DEG",&TURN_DEG},{"ARC",&ARC},
  {"HOME_MIN_TRAVEL",&HOME_MIN_TRAVEL},{"HOME_RADIUS",&HOME_RADIUS},{"MM_PER_TICK",&MM_PER_TICK},
  {"TRACK_START",&TRACK_START},{"START_X",&START_X},{"START_Y",&START_Y},{"START_H",&START_H},
  {"ARENA",&ARENA},{"EDGE_SKIP",&EDGE_SKIP},{"WALL_FIX_TOL",&WALL_FIX_TOL} };
const int NTI = sizeof(TI) / sizeof(TI[0]), NTF = sizeof(TF) / sizeof(TF[0]);

bool setTune(const char* name, float val) {
  for (int i = 0; i < NTI; i++) if (!strcasecmp(name, TI[i].n)) { *TI[i].v = (int)lroundf(val); return true; }
  for (int i = 0; i < NTF; i++) if (!strcasecmp(name, TF[i].n)) { *TF[i].v = val; return true; }

  return false;
}
void listTune() {
  Serial.println("---- tuning (change: set NAME VALUE) ----");
  for (int i = 0; i < NTI; i++) Serial.printf("%-16s %d\n", TI[i].n, *TI[i].v);
  for (int i = 0; i < NTF; i++) Serial.printf("%-16s %.4g\n", TF[i].n, *TF[i].v);
  Serial.println("AUTO_HOME        0 (off, fixed in code - press START to stop)");
}
void saveTune() {                                   // only the changed lines are kept in /tune.txt
  File f = LittleFS.open("/tune.txt", "w");
  if (!f) return;
  for (int i = 0; i < NTI; i++) f.printf("%s %d\n", TI[i].n, *TI[i].v);
  for (int i = 0; i < NTF; i++) f.printf("%s %.6g\n", TF[i].n, *TF[i].v);

  f.close();
}
void loadTune() {
  File f = LittleFS.open("/tune.txt", "r");
  if (!f) return;
  int n = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    int sp = line.indexOf(' ');
    if (sp > 0 && setTune(line.substring(0, sp).c_str(), line.substring(sp + 1).toFloat())) n++;
  }
  f.close();
  Serial.printf("Loaded %d tuning values from /tune.txt (type t to see them)\n", n);
}

void runCmd() {
  cmd[cmdLen] = 0;
  if (!strcmp(cmd, "t")) { listTune(); cmdLen = 0; return; }
  if (!strcmp(cmd, "reset")) { LittleFS.remove("/tune.txt"); Serial.println("Tuning file deleted - press RST to use the values in the code."); cmdLen = 0; return; }
  if (!strncmp(cmd, "set ", 4)) {
    char name[24] = {0}; float val = 0;
    if (sscanf(cmd + 4, "%23s %f", name, &val) == 2 && setTune(name, val)) {
      saveTune();
      Serial.printf("OK %s = %g (saved)\n", name, val);
    } else Serial.println("?? use: set NAME VALUE   (type t for names)");
    cmdLen = 0; return;
  }
  if (cmd[0] == 'X') exportRuns();
  else if (cmd[0] == 's' && cmd[1] == 0) sensorPrintReq = true;
  else if (cmd[0] == 'm' && cmd[1] == 0) motorTestReq = true;
  else if (cmd[0] == 'A') {
    int n = atoi(cmd + 1);
    if (n > 0) {
      File f = LittleFS.open("/exported.txt", "w"); if (f) { f.printf("%d", n); f.close(); }
      LittleFS.remove("/boots.txt");     // boot list was sent -> start a fresh one
      for (int k = 1; k <= n; k++) {      // saved on the PC -> free the robot's flash
        feedWdt();
        String r = "/run" + String(k) + ".csv", m = "/map" + String(k) + ".bin";
        if (LittleFS.exists(r)) LittleFS.remove(r.c_str());
        if (LittleFS.exists(m)) LittleFS.remove(m.c_str());
      }
    }
  }
  else if (strcmp(cmd, "clear") == 0) {
    if (wdtOn) esp_task_wdt_delete(NULL);            // formatting takes a few seconds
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

// ---------- start / stop a run ----------
unsigned long stallSince = 0, backUntil = 0;
int32_t stallEnc = 0;
int stallCount = 0;

bool wallFound = false;     // seek mode until the first wall is seen
void wdtPause()  { if (wdtOn) esp_task_wdt_delete(NULL); }
void wdtResume() { if (wdtOn) { esp_task_wdt_add(NULL); esp_task_wdt_reset(); } }

void beginRun(bool resumed, int activeRun) {
  step(18);
  wdtPause();                                       // flash writes here can be slow: no reset
  wallFound = resumed;
  if (!resumed) rtcStartReq = START_MAGIC;          // if anything resets us now, start again by itself
  running = true;
  digitalWrite(LED, LOW);
  toF = toR1 = toR2 = 0;
  turning = false;
  stopMotors();
  feedWdt();
  delay(resumed ? 300 : 600);        // take your hand away / let the robot settle
  feedWdt();
  if (!mpuOk) { gyroTries = 1; initGyro(); } else calibrateGyro();   // robot must be still (~0.3 s)
  feedWdt();
  runStart = millis();
  lastLog = lastFlush = 0;
  bool keep = resumed && mapValid(activeRun);
  startLog(resumed);
  if (!keep) resetMap(runNumber);               // new map (pose = start spot)
  prevEnc = readEnc(); prevH = M.h;
  turnSumR = turnSumH = 0;
  signAcc = 0; signKnown = keep;
  lastMapSave = millis();
  stallSince = 0; backUntil = 0;
  setActive(true);
  rtcStartReq = 0;
  wdtResume();
  feedWdt();
}

void endRun(const char* why) {
  step(19);
  wdtPause();
  running = false;
  turning = false;
  stopMotors();
  saveMap(runNumber);
  stopLog(why);
  setActive(false);
  Serial.printf("Run ended (%s). Map saved as /map%d.bin - plug in USB to show it.\n", why, runNumber);
  wdtResume();
}

// ---------- START/STOP button ----------
// The button is caught by an interrupt, so a press is never missed (even while booting / busy).
volatile bool btnFlag = false;
volatile unsigned long btnEdgeMs = 0;
volatile int btnCount = 0;
void bootPoll() { if (digitalRead(START_BTN) == LOW) { btnFlag = true; btnCount++; } }   // press while booting
void IRAM_ATTR btnIsr() {
  unsigned long t = millis();
  if (t - btnEdgeMs > 50) { btnFlag = true; btnCount++; }   // ignore contact bounce
  btnEdgeMs = t;
}
bool lastBtn = HIGH;
unsigned long lastPress = 0;

void checkButton() {
  bool b = digitalRead(START_BTN);
  bool press = (lastBtn == HIGH && b == LOW);        // normal polling
  if (btnFlag) {                                     // interrupt saw a press
    btnFlag = false;
    if (b == LOW) press = true;                      // only if it is really held down (not release bounce)
  }
  lastBtn = b;
  if (press) btnCount++;
  if (press && millis() - lastPress > 700) {         // 0.7 s lock: release bounce can't toggle back
    lastPress = millis();
    if (!running) {
      for (int i = 0; i < 6; i++) { digitalWrite(LED, i & 1); delay(80); }   // fast blink = accepted
      beginRun(false, 0);
    }
    else endRun("STOP button");
    btnFlag = false;
    lastPress = millis();                            // lock counts from the END of start/stop
    lastBtn = digitalRead(START_BTN);
  }
}

// =====================================================
bool okF = false, okR1 = false, okR2 = false;

void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();

  pinMode(DIR1, OUTPUT); pinMode(DIR2, OUTPUT);
  pinMode(PWM1, OUTPUT); pinMode(PWM2, OUTPUT);
  pinMode(START_BTN, INPUT_PULLUP);
  // (no interrupt on the button any more - polled instead, see checkButton / bootPoll)
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);                            // LED OFF while starting up
  stopMotors();
  initEncoder();

  bootReason = (int)esp_reset_reason();

  Serial.begin(460800);
  delay(300);

  bootPoll();
  bool fsOk = LittleFS.begin(true);
  bootPoll();
  if (fsOk) loadTune();
  Serial.println(fsOk ? "LittleFS OK" : "LittleFS FAILED - logs off");

  bool rtcRun = (rtcActive & 0xFFFFF000u) == ACTIVE_MAGIC;
  bool fileRun = fsOk && LittleFS.exists("/active");
  bool wasRunning = fileRun || (rtcRun && resetWasAccident(bootReason));
  int activeRun = fileRun ? readActiveRun() : (rtcRun ? (int)(rtcActive & 0xFFF) : 0);
  String lastStep = "";
  if (crumbMagic == CRUMB_MAGIC && resetWasAccident(bootReason) && crumb < sizeof(STEP_NAMES) / sizeof(STEP_NAMES[0]))
    lastStep = String(" lastStep=") + STEP_NAMES[crumb];
  bool startReq = (rtcStartReq == START_MAGIC) && resetWasAccident(bootReason);
  rtcStartReq = 0;
  if (!resetWasAccident(bootReason)) rtcActive = 0;
  bool resume = wasRunning && resetWasAccident(bootReason);
  if (wasRunning && !resume) setActive(false);   // power switch / RST -> don't drive off by itself

  Wire.begin(21, 22);
  Wire.setClock(50000);
  Wire.setTimeOut(25);

  // lasers: keep retrying, never give up (no RST needed)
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
    if (attempts == 3) Wire.begin(21, 22);        // also restart the I2C bus once
  }
  bootPoll();
  okFL = initSensor(sFL, CH_FL);      // optional (map only) - never blocks
  okFR = initSensor(sFR, CH_FR);
  bootPoll();
  initGyro();
  bootPoll();

  bootLog(String("# boot ms=") + millis() + " reason=" + reasonName(bootReason) +
          " sensorTries=" + attempts + " mpu=" + (mpuOk ? "OK" : "NO") + " mpuBus=" + (mpuOwnBus ? "OWN(23/27)" : "main(21/22)") + " bootBias=" + String((int)bootBias) + " enc=" + (encReady ? "OK" : "FAIL") + " FL=" + (okFL ? "OK" : "OFF") + " FR=" + (okFR ? "OK" : "OFF") +
          (wasRunning ? (resume ? " RESUMING_RUN" : " run_was_active_but_power_cycled") : "") +
          lastStep + (fileRun ? "" : (rtcRun ? " (flag from RTC)" : "")) + (startReq ? " START_PRESS_REMEMBERED" : "") +
          " setup_ms=" + (millis() - t));

  Serial.printf("FL: %s  FR: %s (map only)\n", okFL ? "OK" : "OFF", okFR ? "OK" : "OFF");
  Serial.printf("MPU: %s  bias=%.1f\n", mpuOk ? "OK" : "NOT FOUND (turns use time)", gBias);
  Serial.printf("Reset reason: %s\n", reasonName(bootReason));

  if (resume) {
    Serial.println("Reset during a run -> RESUMING by itself");
    beginRun(true, activeRun);
  } else if (startReq) {
    Serial.println("Reset right after START -> starting the run by itself");
    beginRun(false, 0);
  } else if (btnFlag) {
    Serial.println("START was pressed while booting -> starting now");
    btnFlag = false; lastPress = millis();
    beginRun(false, 0);
  } else {
    Serial.println("Ready. Press START.");
  }
  startLoopWdt();
  esp_timer_create_args_t ta = {};
  ta.callback = &motorSafety; ta.name = "msafe";
  esp_timer_handle_t th;
  if (esp_timer_create(&ta, &th) == ESP_OK) esp_timer_start_periodic(th, 100000);   // every 0.1 s
}

// =====================================================
int lastFraw = 1200, lastR1 = 1200, lastR2 = 1200;
unsigned long loopT = 0;

int i2cFailLoops = 0;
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
  loopAliveMs = millis();
  step(1);
  unsigned long t0 = millis();
  int loopMs = (int)(t0 - loopT);
  loopT = t0;

  step(2);
  checkButton();

  // ---- waiting: (almost) no I2C, so nothing can crash while you press START ----
  if (!running) {
    stopMotors();
    digitalWrite(LED, HIGH);                         // LED ON = ready, press START
    step(11);
    handleSerial();
    static unsigned long lastPrint = 0;
    if (sensorPrintReq) {                            // "s" typed in Serial Monitor -> one reading
      sensorPrintReq = false;
      int f  = readSensor(sF,  CH_F,  toF,  lastFraw);
      int r1 = readSensor(sR1, CH_R1, toR1, lastR1);
      int r2 = readSensor(sR2, CH_R2, toR2, lastR2);
      int fl = readOptional(sFL, CH_FL, okFL, toFL, rowFL);
      int fr = readOptional(sFR, CH_FR, okFR, toFR, rowFR);
      Serial.printf("SENSORS  F=%d  R1=%d  R2=%d  FL=%d  FR=%d  enc=%ld  %s\n",
                    f, r1, r2, fl, fr, (long)readEnc(), mpuOk ? "MPU OK" : "(NO MPU)");
    }
    if (motorTestReq) {                              // "m": WHEELS IN THE AIR
      motorTestReq = false;
      const char* names[4] = {"RIGHT forward", "RIGHT back", "LEFT forward", "LEFT back"};
      for (int k = 0; k < 4; k++) {
        int32_t e0 = readEnc();
        for (int i = 0; i < 10; i++) {
          if (k < 2) { setMotor(DIR1, PWM1, 0, FLIP_L); setMotor(DIR2, PWM2, k == 0 ? 160 : -160, FLIP_R); }
          else       { setMotor(DIR2, PWM2, 0, FLIP_R); setMotor(DIR1, PWM1, k == 2 ? 160 : -160, FLIP_L); }
          delay(100); feedWdt();
        }
        stopMotors(); delay(300); feedWdt();
        Serial.printf("MOTOR TEST %-14s right encoder change = %ld %s\n", names[k], (long)(readEnc() - e0),
                      k < 2 ? "(should be about +/-1200)" : "(should be about 0)");
      }
    }
    if (millis() - lastPrint > 1000) {               // no I2C here: nothing can freeze while waiting
      lastPrint = millis();
      Serial.printf("WAIT  ready - press START   button=%s  presses seen=%d   enc=%ld   (s = sensors, m = motor test)\n",
                    digitalRead(START_BTN) == LOW ? "DOWN" : "UP", btnCount, (long)readEnc());
    }
    hF[0] = hF[1] = hF[2] = 1200;
    delay(5);
    return;
  }

  step(3);
  if (turning) updateGyro();                       // 2nd gyro read only while turning (less I2C)
  int to0 = toF + toR1 + toR2;
  step(4);
  int toFbefore = toF;
  int Fraw = readSensor(sF,  CH_F,  toF,  lastFraw);  lastFraw = Fraw;
  static int fFailRow = 0; static unsigned long fReinitMs = 0; static int fReinits = 0;
  if (toF > toFbefore) fFailRow++; else fFailRow = 0;
  if (fFailRow >= 8 && millis() - fReinitMs > 1500) {   // F stopped measuring -> restart it
    fReinitMs = millis(); fReinits++;
    initSensor(sF, CH_F);
    if (logging) logFile.printf("# F REINIT %d at %lu ms\n", fReinits, millis() - runStart);
  }
  bool fDead = fFailRow >= 8;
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
  if (FLr >= 0 && FLr < FL_MIN) FLr = -1;            // fake close readings
  if (fDead && FLr > 0) { Fraw = (int)(FLr * 0.70f) + 40; lastFraw = Fraw; }   // front from FL while F is dead
  step(10);
  static uint8_t frTick = 0;
  static int lastFRr = -1;
  bool frNow = (++frTick >= 3) || turning;              // every 3rd loop (every loop while turning)
  if (frNow) { frTick = 0; lastFRr = readOptional(sFR, CH_FR, okFR, toFR, rowFR); }
  int FRr  = lastFRr;

  hF[0] = hF[1]; hF[1] = hF[2]; hF[2] = Fraw;
  int F = median3(hF[0], hF[1], hF[2]);          // one odd reading can't start a turn


  step(12);
  // ---- speed: fast on straights, slow near the front wall ----
  int spd;
  if (F >= SLOW_START)      spd = BASE;
  else if (F <= FRONT_STOP) spd = SLOW;
  else spd = SLOW + (long)(BASE - SLOW) * (F - FRONT_STOP) / (SLOW_START - FRONT_STOP);

  // ---- turn: start when wall ahead, finish only when front is clear ----
  unsigned long now = millis();
  bool wasTurning = turning;
  bool frClose = (FRr > 0 && FRr < FR_STOP) && R1 < NO_WALL;   // front-right corner about to hit (wall on right)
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
  if (wall1 || turning) wallFound = true;
  bool wall2 = R2 < NO_WALL;
  int left, right;
  char mode;

  if (turning) {
    int ts = (mpuOk && turnAngle > 60) ? TURN_SLOW : TURN;
    mode = 'T'; left = -ts; right = ts;                 // T = turn left (wall ahead)
  } else if (!wall1 && wall2) {
    mode = 'P'; left = SLOW; right = SLOW;              // P = passing wall end
  } else if (!wall1 && !wall2 && !wallFound) {
    mode = 'S'; left = spd; right = spd;                // S = seek: straight until a wall is found
  } else if (!wall1 && !wall2) {
    mode = 'C'; left = SLOW; right = SLOW * ARC;        // C = curve right (corner)
  } else {
    float dist, angle;
    if (wall1 && wall2) { dist = (R1 + R2) / 2.0; angle = R1 - R2; }
    else                { dist = R1;              angle = 0; }
    float steer = KP * (TARGET - dist) - KA * angle;    // + = turn left
    steer = constrain(steer, -spd * 0.6, spd * 0.6);
    mode = 'W'; left = spd - steer; right = spd + steer;   // W = wall follow
  }

  // ---- right wheel stuck? (driven but encoder not moving) -> back up a little ----
  int32_t encNow = readEnc();
  bool kicking = false;
  if (backUntil) {                                   // (re-used as "kick until")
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
  if (kicking) {                                     // left stopped, right full power in its direction
    mode = 'K';
    outL = 0; outR = (right >= 0) ? 255 : -255;
    setMotor(DIR1, PWM1, 0, FLIP_L);
    setMotor(DIR2, PWM2, outR, FLIP_R);
  } else drive(left, right);

  // ---- map ----
  step(14);
  updatePose(mode, wasTurning && !turning);
  step(15);
  if (mode == 'W' && wall1 && wall2 && abs(R1 - R2) < 20 && fabs(gRate) < 20) wallFix(R1, R2);
  if (fabs(gRate) < 60) {                       // no smeared beams while spinning fast
    if (!fDead) mapRay(Fraw, 80, 0, 0, MAP_RANGE);   // (F estimated from FL is not drawn)
    mapRay(R1, 40, -80, -90, MAP_RANGE);
    mapRay(R2r >= 1200 ? 1200 : R2r + R2_OFFSET, -40, -80, -90, MAP_RANGE);
    mapRay(FLr, 70, 60, 45, MAP_RANGE_FL);
    mapRay(FRr, 70, -60, -45, MAP_RANGE);
  }
  M.check = mapCheck();
  step(16);
  if (now - lastMapSave > 15000) { saveMap(runNumber); lastMapSave = now; }   // backup
  step(17);

  writeLog(Fraw, F, R1, R2, FLr, FRr, mode, outL, outR, loopMs);

  // ---- back home after a lap -> stop by itself ----
  if (AUTO_HOME && !turning && M.travel > HOME_MIN_TRAVEL &&
      hypotf(M.x - START_X, M.y - START_Y) < HOME_RADIUS) {
    endRun("HOME (back at start)");
  }
}
