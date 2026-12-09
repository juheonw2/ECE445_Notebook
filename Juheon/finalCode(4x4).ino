/*
 * PATH - Proximity Awareness Through Haptics
 * PCB firmware v6.9-4x4 (4x4 @ 60 Hz, tilt-compensated elevation zoning + cadence haptics)
 *
 * Updates included:
 *  - Zone-switch debounce (ZONE_HOLD_FRAMES = 5, ZONE_SWITCH_MS = 400) to stop tone flickering
 *  - 1-min flash battery logging (RUNLOG_MS = 60000) + runLogInit() guard against 0-min boot overwrites
 *  - Startup LOW -> MID -> HIGH audio self-test tones
 *  - 3-tier distance haptic cadence for LOW/MID obstacles:
 *      > 1.3 m: slow pulse (160 ms ON / 340 ms OFF @ 2.65 V)
 *      0.7 - 1.3 m: fast pulse (130 ms ON / 110 ms OFF @ 2.85 V)
 *      <= 0.7 m: solid continuous @ 3.00 V
 *  - Updated checkMotorCurrent() to sample after 120 ms of active PWM drive.
 *
 * PCB pin map (ESP32-S3-WROOM-1 module pin -> GPIO)
 *   ToF  (I2C0)  SDA IO7 | SCL IO8 | LPn IO4 | I2C_RST IO5 | INT IO6
 *   IMU + fuel gauge (I2C1)  SDA IO10 | SCL IO11 | INT IO9 | RST IO13 | BOOTN IO14 | CLKSEL0 IO12
 *   Motor  PWM_MOT IO2 | ISNS_MOT IO1 (ADC)
 *   Speaker amp  DIN IO17 | BCLK IO18 | LRCLK IO21
 *   Status LED D4 IO16
 *
 * Arduino IDE: Board "ESP32S3 Dev Module", USB CDC On Boot = Enabled, Serial 115200.
 */

#include <Wire.h>
#include <math.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "SparkFun_BNO08x_Arduino_Library.h"
#include "Adafruit_MAX1704X.h"
#include <driver/i2s.h>
#include <Preferences.h>

// ===================== CALIBRATION (check before the demo) =====================
// ToF orientation. Use 'g' with a hand at the top / left of the view to confirm.
#define TOF_FLIP_ROWS   1      // 1 = top and bottom swapped (sensor upside down)
#define TOF_FLIP_COLS   1      // 1 = left and right swapped (Tx on left, Rx on right)

// Tilt axis. Use 't' and tip the cane up: tilt should go positive.
#define TILT_AXIS       1      // 0 = IMU pitch, 1 = IMU roll
#define TILT_SIGN       1      // flip to -1 if tipping up reads negative

// Optional: set USE_FIXED_LEVEL to 1 and enter the upright raw roll/pitch from 't'
// so level calibration does not depend on how the cane is held at boot.
#define USE_FIXED_LEVEL 0
#define FIXED_TILT_DEG  0.0f

#define MOUNT_H_MM      900    // sensor height above the floor in normal use
// ==============================================================================

// ===================== BEHAVIOUR =====================
#define GRID            4      // 4x4 mode (16 zones)
#define TOF_FREQ_HZ     60     // 60 Hz max for 4x4 (16.7 ms frame period)
#define TOF_FOV_DEG     45.0f
#define ZONE_DEG        (TOF_FOV_DEG / GRID)   // 11.25 deg/zone

#define DETECT_MAX_MM   2000   // turn ON at or inside 2.0 m
#define RELEASE_MAX_MM  2200   // stay ON until beyond 2.2 m (hysteresis)
#define TRACK_MAX_MM    3500   // fast-approach tracking range
#define FLOOR_MAX_MM    120    // anything computed lower than this is floor
#define LOW_MAX_DEG    -12.0f  // LOW below this tilt-compensated elevation angle (row 3 when level)
#define MID_MAX_DEG     12.0f  // MID between LOW_MAX_DEG and MID_MAX_DEG (rows 1-2), HIGH above (row 0)
#define TILT_CLAMP_DEG  15.0f  // clamp tilt compensation to prevent cos(elev) inversion
#define CLUSTER_MM      250    // zones within this of the nearest belong to the same object
#define MIN_CLUSTER_Z   1      // 1 zone in 4x4 = 4 zones in 8x8
#define CONFIRM_MS      0      // 0 = immediate alert on first valid frame
#define GAP_FRAMES      6      // ~100 ms of missed frames tolerated at 60 Hz before path clears
#define ZONE_HOLD_FRAMES 5     // new zone must hold ~83 ms (@ 60 Hz) before switching
#define ZONE_SWITCH_MS   400   // minimum time between zone-change tone interrupts

#define HAPTIC_START_MM 2000   // haptic starts here (synchronous with audio)
#define HAPTIC_MID_MM   1300   // 0.7 - 1.3 m: fast pulse | > 1.3 m: slow pulse
#define HAPTIC_CLOSE_MM 700    // <= 0.7 m: solid continuous at HAPTIC_MAX_V
#define HAPTIC_FAR_V    2.65f  // slow-pulse motor voltage
#define HAPTIC_MID_V    2.85f  // fast-pulse motor voltage
#define HAPTIC_MAX_V    3.00f  // solid continuous motor voltage
#define KICK_MS         40     // short start-up kick to break stiction
#define PULSE_V         3.00f
#define HIGH_PULSE_MS   250    // pulse duration for HIGH-zone alerts and repeats

#define AUDIO_SYNC_DELAY_MS 0  // optional: set 35-50 ms if audio feels ahead of ERM spin-up
#define COOLDOWN_MS     1750   // repeat beep interval in the same zone
#define FAST_MMS        2000   // closing speed that counts as fast approach
#define FAST_ALERT_MM   3000   // only alert fast approach inside this distance
#define FAST_JUMP_MM    500    // bigger frame-to-frame jump = different object, restart tracking
#define FAST_REARM_MS   1500
#define FAST_BURST_MS   400    // protect 3-beep / 3-pulse burst from normal alert override

#define DROP_TILT_DEG   35.0f  // rotation from the level pose that counts as lying down
#define DROP_STILL_MS   1500   // must be still and rotated this long
#define DROP_ALERT_MS   5000

#define TAP_THRESH      8.0f   // m/s^2 linear acceleration spike that counts as a tap
#define TAP_DEBOUNCE_MS 120
#define TAP_WINDOW_MS   1500   // 3+ taps must land inside this
#define TAP_SETTLE_MS   400    // wait this long after the last tap before toggling
#define TAP_STILL_MS    1000   // cane must be still this long before the first tap

#define ISNS_OPEN_MA    15     // on-current below this while driven = motor disconnected
#define ISNS_HIGH_MA    250    // on-current above this = overcurrent / stall

#define STATUS_MS       2000
#define BAT_LOG_MS      60000
#define BAT_LOW_PCT     15.0f
#define BAT_LOW_V       3.55f
#define RUNLOG_MS       60000  // save a battery sample to flash every 1 min
#define RUNLOG_MAX      300    // 5 h of 1-min samples (1800 bytes)
// =====================================================

// --- Audio ---
#define SAMPLE_RATE   44100
#define AUDIO_AMP     1350     // sine peak
#define F_LOW         700      // audible on a 1W micro-speaker, clearly low
#define F_MID         1400     // exact octave above LOW
#define F_HIGH        2800     // exact octave above MID
#define F_FAST        3500     // stays distinct above HIGH
#define F_DROP        600      // high enough to actually hear on the floor
#define F_MODE_A      1200
#define F_MODE_B      2000

// --- Pins ---
#define TOF_SDA      7
#define TOF_SCL      8
#define TOF_LPN      4
#define TOF_I2C_RST  5
#define TOF_INT      6
#define BNO_SDA      10
#define BNO_SCL      11
#define BNO_INT      9
#define BNO_RST      13
#define BNO_BOOTN    14
#define BNO_CLKSEL0  12
#define BNO_ADDR     0x4A
#define MOTOR_PIN    2
#define ISNS_PIN     1
#define STATUS_LED   16
#define I2S_BCLK     18
#define I2S_LRC      21
#define I2S_DOUT     17
#define I2S_PORT     I2S_NUM_0

#define MOTOR_PWM_FREQ 20000
#define MOTOR_PWM_RES  8

const int MIN_VALID_MM = 40;

SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData;
BNO08x myIMU;
Adafruit_MAX17048 maxlipo;

bool tofOK = false, imuOK = false, gaugeOK = false;
bool indoorMode = false;
bool verbose = false;

const char* ZONE_NAME[3] = {"LOW", "MID", "HIGH"};
const int   ZONE_FREQ[3] = {F_LOW, F_MID, F_HIGH};

// Defined up here so the Arduino IDE's auto-generated prototypes can see it
struct Obstacle { bool found; int dist; int zone; int height; float elev; int zones; };
struct LogEntry { uint16_t minutes; uint16_t mv; uint16_t pctX10; };

// ===================== AUDIO TASK =====================
struct ToneCmd { uint16_t freq; uint16_t ms; uint8_t timed; uint32_t gen; };
QueueHandle_t toneQ;
volatile uint32_t audioGen = 0;
volatile uint32_t i2sStartMicros = 0;
volatile bool i2sStartFlag = false;

void i2sInit() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 64,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .bck_io_num = I2S_BCLK,
    .ws_io_num = I2S_LRC,
    .data_out_num = I2S_DOUT,
    .data_in_num = I2S_PIN_NO_CHANGE
  };
  i2s_driver_install(I2S_PORT, &cfg, 0, NULL);
  i2s_set_pin(I2S_PORT, &pins);
  i2s_zero_dma_buffer(I2S_PORT);
}

void audioTask(void*) {
  static int16_t buf[256];
  ToneCmd c;
  for (;;) {
    if (xQueueReceive(toneQ, &c, portMAX_DELAY) != pdTRUE) continue;
    if (c.gen != audioGen) continue;                     // cancelled before it started
    int total = (SAMPLE_RATE * (int)c.ms) / 1000;
    int fade = SAMPLE_RATE / 200;                        // 5 ms fade, no clicks
    float phase = 0, inc = 2.0f * PI * c.freq / SAMPLE_RATE;
    bool first = true;
    int n = 0;
    while (n < total) {
      if (c.gen != audioGen) break;                      // cancelled mid-tone
      int chunk = min(256, total - n);
      for (int k = 0; k < chunk; k++, n++) {
        if (c.freq == 0) { buf[k] = 0; continue; }
        float env = 1.0f;
        if (n < fade) env = (float)n / fade;
        else if (total - n < fade) env = (float)(total - n) / fade;
        buf[k] = (int16_t)(AUDIO_AMP * env * sinf(phase));
        phase += inc;
        if (phase > 2.0f * PI) phase -= 2.0f * PI;
      }
      if (first && c.timed) { i2sStartMicros = micros(); i2sStartFlag = true; }
      first = false;
      size_t bw;
      i2s_write(I2S_PORT, buf, chunk * sizeof(int16_t), &bw, portMAX_DELAY);
    }
  }
}

void playNote(uint16_t f, uint16_t ms, bool timed = false) {
  ToneCmd c = {f, ms, (uint8_t)timed, audioGen};
  xQueueSend(toneQ, &c, 0);
}
void stopAudio() { audioGen++; xQueueReset(toneQ); }

// ===================== MOTOR =====================
float vbat = 3.7f;
float contVolts = 0;               // continuous/cadence haptic target (0 = off)
int contOnMs = 0, contPeriodMs = 0;
unsigned long contSince = 0;
unsigned long kickUntil = 0;
unsigned long pulseT0 = 0;
int pulseCount = 0, pulseOnMs = 0, pulsePeriodMs = 0;
int currentDuty = 0;
uint32_t pwmOnMicros = 0;
uint32_t dutyChangeMicros = 0;
bool motorTestActive = false;

int voltsToDuty(float v) {
  if (v <= 0) return 0;
  float vb = (vbat > 3.0f) ? vbat : 3.0f;
  return constrain((int)(v / vb * 255.0f + 0.5f), 0, 255);
}

void writeDuty(int d) {
  if (d == currentDuty) return;
  if (currentDuty == 0 && d > 0) pwmOnMicros = micros();
  ledcWrite(MOTOR_PIN, d);
  dutyChangeMicros = micros();
  currentDuty = d;
}

void startPulses(int count, int onMs, int periodMs) {
  pulseT0 = millis(); pulseCount = count; pulseOnMs = onMs; pulsePeriodMs = periodMs;
}

bool pulseActive(unsigned long now) {
  if (pulseCount == 0) return false;
  unsigned long dt = now - pulseT0;
  if (dt >= (unsigned long)pulsePeriodMs * pulseCount) { pulseCount = 0; return false; }
  return (dt % pulsePeriodMs) < (unsigned long)pulseOnMs;
}

void setContHaptic(float v, int onMs, int periodMs) {
  unsigned long now = millis();
  if (v > 0 && contVolts <= 0) {
    contSince = now;
    kickUntil = now + KICK_MS;
  } else if (v > 0 && periodMs == 0 && currentDuty == 0) {
    kickUntil = now + KICK_MS;
  }
  contVolts = v;
  contOnMs = onMs;
  contPeriodMs = periodMs;
}

void setContVolts(float v) {
  setContHaptic(v, 0, 0);
}

void updateMotor() {
  if (motorTestActive) return;
  unsigned long now = millis();
  float v = 0;
  if (pulseActive(now)) {
    v = PULSE_V;
  } else if (contVolts > 0) {
    if (contPeriodMs > 0) {
      unsigned long phase = (now - contSince) % (unsigned long)contPeriodMs;
      if (phase < (unsigned long)contOnMs) {
        v = (phase < (unsigned long)KICK_MS) ? HAPTIC_MAX_V : contVolts;
      } else {
        v = 0;
      }
    } else {
      v = (now < kickUntil) ? HAPTIC_MAX_V : contVolts;
    }
  }
  writeDuty(voltsToDuty(v));
}

float applyHapticForDistance(int distMm, int maxMm) {
  if (distMm > maxMm) {
    setContHaptic(0, 0, 0);
    return 0;
  }
  if (distMm <= HAPTIC_CLOSE_MM) {
    setContHaptic(HAPTIC_MAX_V, 0, 0);         // solid continuous
    return HAPTIC_MAX_V;
  } else if (distMm <= HAPTIC_MID_MM) {
    setContHaptic(HAPTIC_MID_V, 130, 240);     // fast pulse (~4 Hz)
    return HAPTIC_MID_V;
  } else {
    setContHaptic(HAPTIC_FAR_V, 160, 500);     // slow pulse (2 Hz)
    return HAPTIC_FAR_V;
  }
}

const char* hapticModeName() {
  if (contVolts <= 0) return "off";
  if (contPeriodMs == 0) return "solid";
  if (contPeriodMs <= 300) return "fast pulse";
  return "slow pulse";
}

// --- Current sense: V_ISNS = 10 ohm x average current (0.2 ohm x gain 50, RC averaged) ---
float readIsnsAvgMa() {
  long sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(ISNS_PIN);
  return (sum / 32.0f) / 10.0f;
}

int motorHealth = 0;               // 0 healthy, 1 disconnected, 2 overcurrent
unsigned long lastIsnsCheck = 0;

void checkMotorCurrent() {
  unsigned long now = millis();
  if (contVolts <= 0 || pulseCount || now < kickUntil || currentDuty == 0) return;
  if ((uint32_t)(micros() - pwmOnMicros) < 120000UL) return;   // wait for pulse spin-up + RC settle
  if (now - lastIsnsCheck < 250) return;
  lastIsnsCheck = now;
  float avg = readIsnsAvgMa();
  float on = avg / (currentDuty / 255.0f);
  int h = (on < ISNS_OPEN_MA) ? 1 : (on > ISNS_HIGH_MA) ? 2 : 0;
  if (h != motorHealth) {
    motorHealth = h;
    Serial.print("[MOTOR]  ");
    Serial.print(h == 1 ? "DISCONNECTED (no current while driven)" :
                 h == 2 ? "OVERCURRENT / STALL" : "healthy again");
    Serial.print(" | "); Serial.print(on, 0); Serial.println(" mA on-current");
  }
}

void motorBenchCheck() {
  const float levels[4] = {2.40f, 2.60f, 2.80f, 3.00f};
  Serial.println("[MOTOR]  Bench check. Compare with a multimeter in series with the motor.");
  motorTestActive = true;
  for (int i = 0; i < 4; i++) {
    int d = voltsToDuty(levels[i]);
    ledcWrite(MOTOR_PIN, voltsToDuty(HAPTIC_MAX_V)); delay(KICK_MS);
    ledcWrite(MOTOR_PIN, d);
    delay(800);
    float avg = readIsnsAvgMa();
    float on = (d > 0) ? avg / (d / 255.0f) : 0;
    Serial.print("[MOTOR]  "); Serial.print(levels[i], 2); Serial.print(" V target | duty ");
    Serial.print(d * 100 / 255); Serial.print("% | avg current "); Serial.print(avg, 1);
    Serial.print(" mA (meter should read this) | on-current "); Serial.print(on, 0);
    Serial.print(" mA | ");
    Serial.println(on < ISNS_OPEN_MA ? "DISCONNECTED" : on > ISNS_HIGH_MA ? "OVERCURRENT" : "HEALTHY");
    delay(1200);
  }
  ledcWrite(MOTOR_PIN, 0);
  currentDuty = 0;
  motorTestActive = false;
  Serial.println("[MOTOR]  Bench check done.");
}

// ===================== BATTERY =====================
float batPct = -1;
bool batLowWarned = false;
unsigned long lastBatRead = 0, lastBatLog = 0;

float batRate = 0;   // %/hour from the fuel gauge, negative = draining

void readBattery() {
  if (!gaugeOK) return;
  float v = maxlipo.cellVoltage();
  float p = maxlipo.cellPercent();
  if (!isnan(v) && v > 2.5f) vbat = v;
  if (isnan(p) || (p <= 0.1f && vbat > 3.2f))
    p = constrain((vbat - 3.3f) / (4.2f - 3.3f) * 100.0f, 0.0f, 100.0f);
  batPct = p;
  float r = maxlipo.chargeRate();
  if (!isnan(r)) batRate = r;
}

// ---- Runtime log in flash (survives the battery dying) ----
Preferences prefs;
LogEntry runLog[RUNLOG_MAX];
int runN = 0;
unsigned long lastRunLog = 0;

void runLogInit() {
  prefs.begin("runlog", false);
  static LogEntry tmp[RUNLOG_MAX];
  size_t len = prefs.getBytesLength("cur");
  int n = len / sizeof(LogEntry);
  if (n >= 2 && len <= sizeof(tmp)) {
    prefs.getBytes("cur", tmp, len);
    if (tmp[n - 1].minutes > 0) {           // don't overwrite prev with a 0-min boot
      prefs.putBytes("prev", tmp, len);
    }
  }
  prefs.remove("cur");
}

void runLogAdd() {
  if (!gaugeOK || runN >= RUNLOG_MAX) return;
  runLog[runN].minutes = (uint16_t)(millis() / 60000);
  runLog[runN].mv      = (uint16_t)(vbat * 1000);
  runLog[runN].pctX10  = (uint16_t)(batPct * 10);
  runN++;
  prefs.putBytes("cur", runLog, runN * sizeof(LogEntry));
}

void printRunLog(const char* key, const char* title) {
  static LogEntry tmp[RUNLOG_MAX];
  size_t len = prefs.getBytesLength(key);
  int n = len / sizeof(LogEntry);
  Serial.print("[RUNLOG] "); Serial.print(title);
  if (n == 0) { Serial.println(" | empty"); return; }
  prefs.getBytes(key, tmp, len);
  Serial.print(" | "); Serial.print(n); Serial.println(" samples");
  Serial.println("         time      voltage   charge");
  for (int i = 0; i < n; i++) {
    char b[64];
    snprintf(b, sizeof(b), "         %2d h %02d m   %4.2f V    %5.1f %%",
             tmp[i].minutes / 60, tmp[i].minutes % 60, tmp[i].mv / 1000.0f, tmp[i].pctX10 / 10.0f);
    Serial.println(b);
  }
  int m = tmp[n - 1].minutes;
  Serial.print("[RUNLOG] ran at least "); Serial.print(m / 60); Serial.print(" h ");
  Serial.print(m % 60); Serial.print(" min, ");
  Serial.print(tmp[0].pctX10 / 10.0f, 1); Serial.print("% -> ");
  Serial.print(tmp[n - 1].pctX10 / 10.0f, 1); Serial.println("%");
  float used = (tmp[0].pctX10 - tmp[n - 1].pctX10) / 10.0f;
  if (m > 0 && used >= 0.5f) {
    float rate = used / (m / 60.0f);                       // % per hour
    Serial.print("[RUNLOG] used "); Serial.print(used, 1); Serial.print("% in ");
    Serial.print(m); Serial.print(" min = "); Serial.print(rate, 1);
    Serial.print(" %/h -> projected runtime on a full charge: ");
    Serial.print(100.0f / rate, 1); Serial.println(" h");
  } else if (m > 0) {
    Serial.println("[RUNLOG] not enough drop yet to project runtime");
  }
}

// ===================== IMU =====================
float pitchDeg = 0, rollDeg = 0;
float tiltNeutral = 0;
bool levelSet = false;
unsigned long levelCaptureAt = 0;
float upNow[3] = {0, 0, 1}, upNeutral[3] = {0, 0, 1};
uint8_t stability = 0;
unsigned long lastMotionTime = 0;
bool everMoved = false;

bool initOnboardIMU() {
  pinMode(BNO_BOOTN, OUTPUT);  digitalWrite(BNO_BOOTN, HIGH);
  pinMode(BNO_CLKSEL0, OUTPUT); digitalWrite(BNO_CLKSEL0, HIGH);
  pinMode(BNO_INT, INPUT_PULLUP);
  pinMode(BNO_RST, OUTPUT);
  digitalWrite(BNO_RST, LOW);  delay(50);
  digitalWrite(BNO_RST, HIGH); delay(250);
  Wire1.begin(BNO_SDA, BNO_SCL);
  Wire1.setClock(100000);
  Wire1.setTimeOut(50);
  for (int a = 0; a < 3; a++) {
    if (myIMU.begin(BNO_ADDR, Wire1, -1, -1)) {
      delay(150);
      if (myIMU.enableRotationVector(50)) {
        myIMU.enableStabilityClassifier(250);
        myIMU.enableLinearAccelerometer(10);
        return true;
      }
    }
    delay(200);
  }
  return false;
}

float rawTiltDeg() { return (TILT_AXIS == 1) ? rollDeg : pitchDeg; }
float tiltDeg() {
  if (!imuOK || !levelSet) return 0;
  return TILT_SIGN * (rawTiltDeg() - tiltNeutral);
}

void captureLevel() {
  tiltNeutral = rawTiltDeg();
  for (int i = 0; i < 3; i++) upNeutral[i] = upNow[i];
  levelSet = true;
  Serial.println("[LEVEL]  Level pose captured. Tilt now reads 0.");
}

float rotationFromLevel() {
  float dot = upNow[0] * upNeutral[0] + upNow[1] * upNeutral[1] + upNow[2] * upNeutral[2];
  dot = constrain(dot, -1.0f, 1.0f);
  return acosf(dot) * 180.0f / PI;
}

// --- Multi-tap (3 or more taps) ---
int tapCount = 0;
unsigned long firstTapTime = 0, lastTapTime = 0;

void setMode(bool indoor, const char* src) {
  indoorMode = indoor;
  stopAudio();
  if (indoor) { playNote(F_MODE_A, 100); playNote(F_MODE_B, 100); }
  else        { playNote(F_MODE_B, 100); playNote(F_MODE_A, 100); }
  Serial.print("[MODE]   "); Serial.print(indoor ? "INDOOR" : "OUTDOOR");
  Serial.print(" ("); Serial.print(src); Serial.print(") | ");
  Serial.println(indoor ? "outer side columns ignored" : "full view active");
}

void handleTap(float mag) {
  unsigned long now = millis();
  if (now - lastTapTime < TAP_DEBOUNCE_MS) return;
  if (tapCount == 0 && now - lastMotionTime < TAP_STILL_MS) return;   // cane moving, ignore
  if (tapCount > 0 && now - firstTapTime > TAP_WINDOW_MS) tapCount = 0;
  if (tapCount == 0) firstTapTime = now;
  tapCount++;
  lastTapTime = now;
  Serial.print("[TAP]    "); Serial.print(tapCount); Serial.print(" ("); Serial.print(mag, 1); Serial.println(" m/s^2)");
}

void checkTapSequence() {
  if (tapCount == 0) return;
  unsigned long now = millis();
  if (now - firstTapTime > TAP_WINDOW_MS + TAP_SETTLE_MS) {
    if (tapCount >= 3) {
      setMode(!indoorMode, "3+ taps");
    } else {
      Serial.println("[TAP]    sequence ignored (needs at least 3 taps in 1.5 s)");
    }
    tapCount = 0;
  } else if (tapCount >= 3 && now - lastTapTime > TAP_SETTLE_MS) {
    setMode(!indoorMode, "3+ taps");
    tapCount = 0;
  }
}

// --- Drop ---
unsigned long dropCandidateSince = 0;
bool dropLatched = false;

void startDropAlert() {
  stopAudio();
  for (int t = 0; t < DROP_ALERT_MS; t += 300) { playNote(F_DROP, 150); playNote(0, 150); }
}

void pollIMU() {
  if (!imuOK) return;
  unsigned long now = millis();

  static unsigned long lastImuPoll = 0;
  if (digitalRead(BNO_INT) == LOW || now - lastImuPoll >= 10) {
    lastImuPoll = now;
    if (myIMU.wasReset()) {
      myIMU.enableRotationVector(50);
      myIMU.enableStabilityClassifier(250);
      myIMU.enableLinearAccelerometer(10);
    }
    for (int k = 0; k < 10 && myIMU.getSensorEvent(); k++) {
      uint8_t id = myIMU.getSensorEventID();
      if (id == SENSOR_REPORTID_ROTATION_VECTOR) {
        rollDeg  = myIMU.getRoll()  * 180.0f / PI;
        pitchDeg = myIMU.getPitch() * 180.0f / PI;
        float w = myIMU.getQuatReal(), x = myIMU.getQuatI(), y = myIMU.getQuatJ(), z = myIMU.getQuatK();
        upNow[0] = 2 * (x * z - w * y);
        upNow[1] = 2 * (y * z + w * x);
        upNow[2] = 1 - 2 * (x * x + y * y);
      } else if (id == SENSOR_REPORTID_STABILITY_CLASSIFIER) {
        stability = myIMU.getStabilityClassifier();
        if (stability == 4) {                         // in motion
          lastMotionTime = millis();
          everMoved = true;
          if (dropLatched) { dropLatched = false; Serial.println("[DROP]   cane picked up, drop alert re-armed"); }
        }
      } else if (id == SENSOR_REPORTID_LINEAR_ACCELERATION) {
        float ax = myIMU.getLinAccelX(), ay = myIMU.getLinAccelY(), az = myIMU.getLinAccelZ();
        float mag = sqrtf(ax * ax + ay * ay + az * az);
        if (mag > TAP_THRESH) handleTap(mag);
      }
    }
  }

  now = millis();
  if (!levelSet && levelCaptureAt && now > levelCaptureAt) captureLevel();
  checkTapSequence();

  // Drop: was moving, now still (on table / stationary) and rotated well away from the level pose
  bool still = (stability == 1 || stability == 2);
  float rot = levelSet ? rotationFromLevel() : 0;
  if (everMoved && levelSet && !dropLatched && still && rot > DROP_TILT_DEG) {
    if (!dropCandidateSince) dropCandidateSince = now;
    if (now - dropCandidateSince > DROP_STILL_MS) {
      dropLatched = true;
      Serial.print("[DROP]   cane down (rotated "); Serial.print(rot, 0);
      Serial.print(" deg, still) | "); Serial.print(F_DROP); Serial.println(" Hz beeps for 5 s");
      startDropAlert();
    }
  } else {
    dropCandidateSince = 0;
  }
}

// ===================== ToF ANALYSIS =====================
int   zDist[GRID][GRID];      // horizontal forward distance, mm
int   zHeight[GRID][GRID];    // height above floor, mm
float zElev[GRID][GRID];      // tilt-compensated elevation angle, deg
char  zType[GRID][GRID];      // '.' none, 'F' floor, 'x' ignored (indoor), 'L','M','H'

Obstacle analyzeFrame(int &fastNearest, bool inAlert) {
  Obstacle ob = {false, 999999, 1, 0, 0.0f, 0};
  fastNearest = 999999;
  float tilt = constrain(tiltDeg(), -TILT_CLAMP_DEG, TILT_CLAMP_DEG);
  const float half = (GRID - 1) * 0.5f;   // 1.5 for 4x4
  const int maxD = inAlert ? RELEASE_MAX_MM : DETECT_MAX_MM;

  for (int r = 0; r < GRID; r++) {
    for (int c = 0; c < GRID; c++) {
      zType[r][c] = '.';
    }
  }

  for (int i = 0; i < GRID * GRID; i++) {
    uint8_t s = measurementData.target_status[i];
    int16_t d = measurementData.distance_mm[i];
    if (!((s == 5 || s == 9) && d >= MIN_VALID_MM)) continue;
    int rr = i / GRID, rc = i % GRID;
    int r = TOF_FLIP_ROWS ? (GRID - 1 - rr) : rr;
    int c = TOF_FLIP_COLS ? (GRID - 1 - rc) : rc;
    float elevDeg = (half - r) * ZONE_DEG + tilt;   // + = above horizontal
    float elev = elevDeg * DEG_TO_RAD;
    float side = ((c - half) * ZONE_DEG) * DEG_TO_RAD;
    int h  = MOUNT_H_MM + (int)(d * sinf(elev));
    int hd = (int)(d * cosf(elev) * cosf(side));
    if (hd < MIN_VALID_MM) continue;                 // reject overhead / behind-plane projections
    zDist[r][c] = hd;
    zHeight[r][c] = h;
    zElev[r][c] = elevDeg;
    if (h < FLOOR_MAX_MM) { zType[r][c] = 'F'; continue; }
    zType[r][c] = (elevDeg < LOW_MAX_DEG) ? 'L' : (elevDeg < MID_MAX_DEG) ? 'M' : 'H';
    if (c >= 1 && c <= 2 && hd <= TRACK_MAX_MM && hd < fastNearest) fastNearest = hd;
    if (indoorMode && (c < 1 || c > 2)) { zType[r][c] = 'x'; continue; }
    if (hd <= maxD && hd < ob.dist) { ob.dist = hd; ob.found = true; }
  }
  if (!ob.found) return ob;

  // Object = zones within CLUSTER_MM of the nearest.
  int hs[GRID * GRID];
  float es[GRID * GRID];
  int n = 0;
  for (int r = 0; r < GRID; r++) {
    for (int c = 0; c < GRID; c++) {
      char t = zType[r][c];
      if ((t == 'L' || t == 'M' || t == 'H') && zDist[r][c] <= ob.dist + CLUSTER_MM && zDist[r][c] <= maxD) {
        hs[n] = zHeight[r][c];
        es[n] = zElev[r][c];
        n++;
      }
    }
  }
  if (n < MIN_CLUSTER_Z) { ob.found = false; return ob; }

  for (int a = 0; a < n; a++) {
    for (int b = a + 1; b < n; b++) {
      if (hs[b] < hs[a]) { int t = hs[a]; hs[a] = hs[b]; hs[b] = t; }
      if (es[b] < es[a]) { float t = es[a]; es[a] = es[b]; es[b] = t; }
    }
  }
  ob.height = hs[n / 2];
  ob.elev = es[n / 2];
  ob.zones = n;

  bool hasLow  = (es[0] < LOW_MAX_DEG);
  bool hasHigh = (es[n - 1] >= MID_MAX_DEG);
  if (hasLow && hasHigh) {
    ob.zone = 1;                       // spans LOW to HIGH (wall, door, person) -> always MID
  } else if (ob.elev < LOW_MAX_DEG) {
    ob.zone = 0;                       // LOW
  } else if (ob.elev < MID_MAX_DEG || es[0] < 0.0f) {
    ob.zone = 1;                       // MID (or extends down to/below horizontal)
  } else {
    ob.zone = 2;                       // truly overhead only -> HIGH
  }
  return ob;
}

void printGrid() {
  Serial.println("[GRID]   4x4 distance in cm + zone (L/M/H, F floor, x ignored). TOP row first, LEFT column first.");
  for (int r = 0; r < GRID; r++) {
    Serial.print("         ");
    for (int c = 0; c < GRID; c++) {
      char t = zType[r][c];
      if (t == '.') { Serial.print("   . "); continue; }
      char b[8]; snprintf(b, sizeof(b), "%4d%c", zDist[r][c] / 10, t);
      Serial.print(b);
    }
    Serial.println();
  }
}

// ===================== ALERT STATE =====================
enum { ST_CLEAR, ST_CONFIRMING, ST_ALERT };
int state = ST_CLEAR;
unsigned long presentSince = 0;
int missFrames = 0;
int alertZone = -1;
int pendingZone = -1;
int pendingZoneFrames = 0;
unsigned long lastZoneSwitch = 0;
unsigned long lastBeep = 0;
bool highPulseDone = false;
Obstacle lastOb = {false, 0, 1, 0, 0.0f, 0};

// Fast approach tracker (12 frames @ 60 Hz = ~183 ms window)
const int FH = 12;
int fastD[FH]; unsigned long fastT[FH]; int fastN = 0;
unsigned long lastFast = 0;

// Timing printout for the latency requirements
bool timingPending = false;
uint32_t tFrame = 0, tPWM = 0;

// 4x4 zone count thresholds (scaled 1/4 from 8x8's 20 / 8)
const char* sizeName(int z) { return (z >= 5) ? "L" : (z >= 2) ? "M" : "S"; }
int beepMs(int z)          { return (z >= 5) ? 250 : (z >= 2) ? 200 : 150; }

void playZoneCue(const Obstacle& ob, bool timed) {
  stopAudio();
  i2sStartFlag = false;
  if (timed && AUDIO_SYNC_DELAY_MS > 0) playNote(0, AUDIO_SYNC_DELAY_MS, false);
  playNote(ZONE_FREQ[ob.zone], beepMs(ob.zones), timed);
}

float fastClosingSpeed() {
  if (fastN < 8) return 0;
  float mt = 0, md = 0;
  for (int i = 0; i < fastN; i++) { mt += (fastT[i] - fastT[0]); md += fastD[i]; }
  mt /= fastN; md /= fastN;
  float num = 0, den = 0;
  for (int i = 0; i < fastN; i++) {
    float t = (fastT[i] - fastT[0]) - mt;
    num += t * (fastD[i] - md);
    den += t * t;
  }
  if (den <= 0) return 0;
  return -(num / den) * 1000.0f;     // mm/s, positive = closing
}

void trackFast(int d, unsigned long now) {
  if (d > TRACK_MAX_MM) { fastN = 0; return; }
  if (fastN > 0 && abs(d - fastD[fastN - 1]) > FAST_JUMP_MM) fastN = 0;   // new object
  if (fastN == FH) {
    for (int i = 1; i < FH; i++) { fastD[i - 1] = fastD[i]; fastT[i - 1] = fastT[i]; }
    fastN--;
  }
  fastD[fastN] = d; fastT[fastN] = now; fastN++;
}

void processFrame(uint32_t frameMicros) {
  unsigned long now = millis();
  int fastNearest;
  Obstacle ob = analyzeFrame(fastNearest, state == ST_ALERT);

  if (dropLatched) {                 // cane is on the floor: no obstacle cues until picked up
    if (state != ST_CLEAR) {
      state = ST_CLEAR; alertZone = -1; highPulseDone = false;
      pendingZone = -1; pendingZoneFrames = 0;
    }
    setContVolts(0); fastN = 0; digitalWrite(STATUS_LED, LOW);
    updateMotor();
    return;
  }

  // ---- Fast approach (skips the confirm window and the cooldown) ----
  trackFast(fastNearest, now);
  float closing = fastClosingSpeed();
  if (closing > FAST_MMS && fastNearest <= FAST_ALERT_MM && now - lastFast > FAST_REARM_MS) {
    lastFast = now;
    stopAudio();
    i2sStartFlag = false;
    if (AUDIO_SYNC_DELAY_MS > 0) playNote(0, AUDIO_SYNC_DELAY_MS, false);
    playNote(F_FAST, 60, true); playNote(0, 60); playNote(F_FAST, 60); playNote(0, 60); playNote(F_FAST, 60);
    startPulses(3, 60, 120);
    uint32_t mark = dutyChangeMicros;
    updateMotor();
    tFrame = frameMicros; tPWM = (dutyChangeMicros != mark) ? dutyChangeMicros : 0; timingPending = true;
    lastBeep = now;
    Serial.print("[FAST]   closing "); Serial.print(closing / 1000.0f, 1);
    Serial.print(" m/s at "); Serial.print(fastNearest / 1000.0f, 2);
    Serial.println(" m | 3 beeps + 3 pulses");
    return;
  }
  if (lastFast && now - lastFast < FAST_BURST_MS) { updateMotor(); return; }

  // ---- Presence / confirm window ----
  bool newAlert = false;
  if (ob.found) {
    missFrames = 0;
    lastOb = ob;
    if (state == ST_CLEAR) {
      state = ST_CONFIRMING; presentSince = now;
      if (CONFIRM_MS > 0) {
        Serial.print("[DETECT] "); Serial.print(ZONE_NAME[ob.zone]); Serial.print(" ");
        Serial.print(ob.dist / 1000.0f, 2); Serial.print(" m | confirming for ");
        Serial.print(CONFIRM_MS / 1000.0f, 1); Serial.println(" s");
      }
    }
    if (state == ST_CONFIRMING && now - presentSince >= CONFIRM_MS) { state = ST_ALERT; newAlert = true; }
  } else if (state != ST_CLEAR && ++missFrames > GAP_FRAMES) {
    if (state == ST_CONFIRMING) {
      Serial.print("[IGNORE] object left after "); Serial.print((now - presentSince) / 1000.0f, 1);
      Serial.println(" s, no alert");
    } else {
      Serial.println("[CLEAR]  path clear");
    }
    state = ST_CLEAR; alertZone = -1; highPulseDone = false;
    pendingZone = -1; pendingZoneFrames = 0;
    setContVolts(0);
    digitalWrite(STATUS_LED, LOW);
  }

  if (state != ST_ALERT || !ob.found) { updateMotor(); return; }

  // ---- Alerting (with zone-switch debounce) ----
  digitalWrite(STATUS_LED, HIGH);

  bool zoneChanged = false;
  int prevZone = alertZone;
  if (newAlert) {
    alertZone = ob.zone;
    pendingZone = -1;
    pendingZoneFrames = 0;
    lastZoneSwitch = now;
  } else if (ob.zone != alertZone) {
    if (ob.zone == pendingZone) {
      pendingZoneFrames++;
    } else {
      pendingZone = ob.zone;
      pendingZoneFrames = 1;
    }
    if (pendingZoneFrames >= ZONE_HOLD_FRAMES && (now - lastZoneSwitch >= ZONE_SWITCH_MS)) {
      zoneChanged = true;
      alertZone = ob.zone;
      pendingZone = -1;
      pendingZoneFrames = 0;
      lastZoneSwitch = now;
    }
  } else {
    pendingZone = -1;
    pendingZoneFrames = 0;
  }

  // Use the debounced zone for audio, haptics, and status
  ob.zone = alertZone;
  lastOb.zone = alertZone;

  int maxHapticMm = (state == ST_ALERT) ? RELEASE_MAX_MM : HAPTIC_START_MM;
  bool hapticWasOff = (contVolts <= 0);
  float hv = 0;
  if (ob.zone == 2) {
    setContVolts(0);                           // HIGH zone pulses instead of continuous/cadence
  } else {
    hv = applyHapticForDistance(ob.dist, maxHapticMm);
  }

  bool pulseNow = false;
  if (ob.zone == 2 && !highPulseDone) { startPulses(1, HIGH_PULSE_MS, HIGH_PULSE_MS + 10); highPulseDone = true; pulseNow = true; }
  if (ob.zone != 2) highPulseDone = false;
  uint32_t mark = dutyChangeMicros;
  updateMotor();
  uint32_t pwmT = (dutyChangeMicros != mark) ? dutyChangeMicros : 0;

  if (newAlert || zoneChanged) {
    playZoneCue(ob, true);
    lastBeep = now;
    tFrame = frameMicros;
    tPWM = pwmT;
    timingPending = true;
    Serial.print(newAlert ? "[ALERT]  " : "[ZONE]   ");
    if (zoneChanged) { Serial.print(ZONE_NAME[prevZone]); Serial.print(" -> "); }
    Serial.print(ZONE_NAME[ob.zone]); Serial.print(" "); Serial.print(ob.dist / 1000.0f, 2);
    Serial.print(" m, elev "); Serial.print(ob.elev, 1);
    Serial.print(" deg, height "); Serial.print(ob.height / 1000.0f, 2);
    Serial.print(" m, size "); Serial.print(sizeName(ob.zones));
    Serial.print(" | beep "); Serial.print(ZONE_FREQ[ob.zone]); Serial.print(" Hz ");
    Serial.print(beepMs(ob.zones)); Serial.print(" ms");
    if (zoneChanged) Serial.print(" | cooldown bypassed");
    if (pulseNow) { Serial.print(" | pulse "); Serial.print(HIGH_PULSE_MS); Serial.print(" ms"); }
    else if (hv > 0) {
      Serial.print(" | haptic "); Serial.print(hapticModeName());
      Serial.print(" "); Serial.print(hv, 2); Serial.print(" V");
    } else {
      Serial.print(" | haptic off (beyond "); Serial.print(HAPTIC_START_MM / 1000.0f, 1); Serial.print(" m)");
    }
    Serial.println();
  } else if (now - lastBeep >= COOLDOWN_MS) {
    playZoneCue(ob, false);
    if (ob.zone == 2) {
      startPulses(1, HIGH_PULSE_MS, HIGH_PULSE_MS + 10);
      updateMotor();
    }
    lastBeep = now;
    Serial.print("[BEEP]   "); Serial.print(ZONE_NAME[ob.zone]); Serial.print(" repeat ");
    Serial.print(ob.dist / 1000.0f, 2);
    Serial.println(ob.zone == 2 ? " m | pulse" : " m");
  }

  if (hapticWasOff && hv > 0 && !newAlert) {
    Serial.print("[HAPTIC] on at "); Serial.print(ob.dist / 1000.0f, 2);
    Serial.print(" m | "); Serial.print(hapticModeName());
    Serial.print(" "); Serial.print(hv, 2); Serial.println(" V");
  }
}

void printTimingIfReady() {
  if (!timingPending || !i2sStartFlag) return;
  timingPending = false;
  float audioMs = (i2sStartMicros - tFrame) / 1000.0f;
  Serial.print("[TIMING] frame->audio "); Serial.print(audioMs, 2); Serial.print(" ms");
  if (tPWM) {
    float hapMs = (int32_t)(tPWM - tFrame) / 1000.0f;
    float gap = fabs((int32_t)(i2sStartMicros - tPWM) / 1000.0f);
    Serial.print(" | frame->haptic "); Serial.print(hapMs, 2);
    Serial.print(" ms | PWM-I2S gap "); Serial.print(gap, 2); Serial.print(" ms");
  }
  Serial.println();
}

// ===================== SERIAL =====================
void printHelp() {
  Serial.println("Keys:  i indoor | o outdoor | n set level | g grid | t tilt | m motor check");
  Serial.println("       b battery | r runtime log | v verbose frames | h help");
}

void printBattery() {
  if (!gaugeOK) { Serial.println("[BAT]    fuel gauge not found"); return; }
  unsigned long m = millis() / 60000;
  Serial.print("[BAT]    "); Serial.print(vbat, 2); Serial.print(" V | ");
  Serial.print(batPct, 1); Serial.print("% | running "); Serial.print(m / 60);
  Serial.print(" h "); Serial.print(m % 60); Serial.print(" min");
  if (batRate < -0.5f) {
    Serial.print(" | draining "); Serial.print(-batRate, 1); Serial.print(" %/h, about ");
    Serial.print(batPct / -batRate, 1); Serial.print(" h left");
  } else if (batRate > 0.5f) {
    Serial.print(" | CHARGING (USB plugged in)");
  }
  Serial.println();
}

void handleSerial() {
  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c == 'i') setMode(true, "serial");
    else if (c == 'o') setMode(false, "serial");
    else if (c == 'n') captureLevel();
    else if (c == 'g') printGrid();
    else if (c == 'm') motorBenchCheck();
    else if (c == 'b') printBattery();
    else if (c == 'r') { readBattery(); runLogAdd(); printRunLog("prev", "previous run"); printRunLog("cur", "this run"); }
    else if (c == 'v') { verbose = !verbose; Serial.print("[VERBOSE] "); Serial.println(verbose ? "on" : "off"); }
    else if (c == 'h') printHelp();
    else if (c == 't') {
      Serial.print("[TILT]   pitch "); Serial.print(pitchDeg, 1); Serial.print(" | roll "); Serial.print(rollDeg, 1);
      Serial.print(" | using "); Serial.print(TILT_AXIS ? "roll" : "pitch");
      Serial.print(" | tilt from level "); Serial.print(tiltDeg(), 1); Serial.println(" deg");
    }
  }
}

unsigned long lastStatus = 0;
void printStatus() {
  Serial.print("[STATUS] ");
  if (state == ST_ALERT) {
    Serial.print(ZONE_NAME[lastOb.zone]); Serial.print(" "); Serial.print(lastOb.dist / 1000.0f, 2); Serial.print(" m");
    Serial.print(" | haptic "); Serial.print(hapticModeName());
    Serial.print(" ("); Serial.print(currentDuty * 100 / 255); Serial.print("%)");
  } else if (state == ST_CONFIRMING) {
    Serial.print("confirming "); Serial.print((millis() - presentSince) / 1000.0f, 1); Serial.print(" s");
  } else {
    Serial.print("clear");
  }
  Serial.print(" | tilt "); Serial.print(tiltDeg(), 1);
  Serial.print(" | "); Serial.print(indoorMode ? "INDOOR" : "OUTDOOR");
  if (gaugeOK) { Serial.print(" | bat "); Serial.print(batPct, 0); Serial.print("%"); }
  if (!imuOK) Serial.print(" | IMU OFF");
  if (motorHealth == 1) Serial.print(" | MOTOR DISCONNECTED");
  Serial.println();
}

// ===================== SETUP / LOOP =====================
void setup() {
  ledcAttach(MOTOR_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcWrite(MOTOR_PIN, 0);
  pinMode(STATUS_LED, OUTPUT); digitalWrite(STATUS_LED, LOW);
  analogSetPinAttenuation(ISNS_PIN, ADC_11db);

  Serial.begin(115200);
  delay(1000);

  i2sInit();
  toneQ = xQueueCreate(48, sizeof(ToneCmd));
  xTaskCreatePinnedToCore(audioTask, "audio", 4096, NULL, 2, NULL, 0);

  pinMode(TOF_LPN, OUTPUT);     digitalWrite(TOF_LPN, HIGH);
  pinMode(TOF_I2C_RST, OUTPUT); digitalWrite(TOF_I2C_RST, LOW);
  pinMode(TOF_INT, INPUT);

  imuOK = initOnboardIMU();

  gaugeOK = maxlipo.begin(&Wire1);
  if (gaugeOK) { maxlipo.quickStart(); delay(400); readBattery(); }
  runLogInit();
  runLogAdd();                       // sample at power-on

  Wire.begin(TOF_SDA, TOF_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(50);
  if (myImager.begin(0x29, Wire)) {
    myImager.setResolution(GRID * GRID);
    myImager.setRangingFrequency(TOF_FREQ_HZ);
    myImager.startRanging();
    tofOK = true;
  }

  Serial.println();
  Serial.println("================ PATH ready ================");
  Serial.print("ToF "); Serial.print(tofOK ? "OK (4x4, 60 Hz)" : "NOT FOUND");
  Serial.print(" | IMU "); Serial.print(imuOK ? "OK" : "NOT FOUND");
  Serial.print(" | Battery ");
  if (gaugeOK) { Serial.print(vbat, 2); Serial.print(" V, "); Serial.print(batPct, 0); Serial.println("%"); }
  else Serial.println("gauge not found");
  Serial.print("Mode OUTDOOR | Confirm window "); Serial.print(CONFIRM_MS / 1000.0f, 1);
  Serial.print(" s | Detect range "); Serial.print(DETECT_MAX_MM / 1000.0f, 2);
  Serial.print(" m (release "); Serial.print(RELEASE_MAX_MM / 1000.0f, 2); Serial.println(" m)");
  printHelp();
  Serial.println("============================================");

  // Battery level buzz: 3 = high, 2 = medium, 1 long = low
  if (gaugeOK) {
    int n = (batPct >= 75) ? 3 : (batPct >= 30) ? 2 : 1;
    int on = (n == 1) ? 500 : 150;
    for (int i = 0; i < n; i++) {
      ledcWrite(MOTOR_PIN, voltsToDuty(PULSE_V)); delay(on);
      ledcWrite(MOTOR_PIN, 0); delay(150);
    }
  }
  playNote(F_LOW, 150);
  playNote(0, 80);
  playNote(F_MID, 150);
  playNote(0, 80);
  playNote(F_HIGH, 150);
  delay(650);

  if (imuOK) {
    if (USE_FIXED_LEVEL) {
      tiltNeutral = FIXED_TILT_DEG;
      levelSet = true;
      Serial.print("[LEVEL]  Using fixed level tilt "); Serial.print(FIXED_TILT_DEG, 1); Serial.println(" deg.");
    } else {
      levelCaptureAt = millis() + 3000;
      Serial.println("[LEVEL]  Hold the cane in its normal position. Capturing level in 3 s (or press n).");
    }
  }
  lastMotionTime = millis();
}

void loop() {
  handleSerial();
  pollIMU();

  if (tofOK && myImager.isDataReady() && myImager.getRangingData(&measurementData)) {
    uint32_t t = micros();
    processFrame(t);
    if (verbose) {
      Serial.print("[FRAME]  nearest ");
      if (lastOb.found) { Serial.print(lastOb.dist); Serial.print(" mm "); Serial.print(ZONE_NAME[lastOb.zone]); }
      else Serial.print("none");
      Serial.print(" | tilt "); Serial.println(tiltDeg(), 1);
    }
  }

  updateMotor();
  checkMotorCurrent();
  printTimingIfReady();

  unsigned long now = millis();
  if (now - lastBatRead > 2000) {
    lastBatRead = now;
    readBattery();
    if (gaugeOK && !batLowWarned && (batPct < BAT_LOW_PCT || vbat < BAT_LOW_V)) {
      batLowWarned = true;
      Serial.println("[BAT]    LOW BATTERY | charge soon");
      runLogAdd();
      playNote(F_LOW, 150); playNote(0, 100); playNote(F_LOW, 150);
    }
  }
  if (now - lastBatLog > BAT_LOG_MS) { lastBatLog = now; printBattery(); }
  if (now - lastRunLog > RUNLOG_MS)  { lastRunLog = now; runLogAdd(); }
  if (now - lastStatus > STATUS_MS) { lastStatus = now; printStatus(); }

  delay(1);
}
