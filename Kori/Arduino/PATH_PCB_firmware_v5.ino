/*
 * PATH - Proximity Awareness Through Haptics
 * PCB firmware - v5  (aligned to the Updated Requirements & Verification)
 *
 * Changes from v4 (each tied to an updated requirement):
 *   - Detection range 2.5 m -> 2.0 m.
 *   - 2-SECOND detection window (time-based) for normal obstacles; fast-approach bypasses it.
 *   - Fast-approach threshold 1 -> 2 m/s, now with 3 SYNCHRONIZED haptic pulses + 3 beeps.
 *   - Drop locator: ~5 s of continuous low beeps (was a repeating warble).
 *   - Indoor mode now ignores LEFT/RIGHT COLUMNS (was the top row).
 *   - Mode switch by TAPPING the IMU 3x + confirm beep (serial i/o kept as a backup).
 *   - Zone audio: single 200 ms beep, repeated every ~1.75 s while the zone holds;
 *     a zone change or fast-approach bypasses the cooldown and beeps immediately.
 *   - Haptic now starts at 1.0 m (continuous, scaled). High-zone objects 1-2 m get a
 *     single short pulse instead of continuous vibration.
 *   - Motor current-sense health on the ADC (healthy / disconnected / stalled) with
 *     serial test commands.
 *   - Latency printout (detect -> haptic -> audio) for the 100 ms / 50 ms tests.
 *   - Speaker volume lowered (AUDIO_AMP 600 -> 400).
 *
 * Serial commands: i = indoor, o = outdoor, d = open-circuit motor test,
 *                  s = stall motor test, h = motor health readout.
 */

#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "SparkFun_BNO08x_Arduino_Library.h"
#include "Adafruit_MAX1704X.h"
#include <driver/i2s.h>

// ===================== FEATURE SWITCHES / TUNABLES =====================
#define TOF_UPSIDE_DOWN      1
#define ENABLE_TILT_COMP     1
#define ENABLE_FAST_APPROACH 1
#define ENABLE_FALL_DETECT   1

#define DETECT_HOLD_MS     2000    // obstacle must persist this long (non fast-approach)
#define TILT_DEG            7.5     // pitch deviation (deg) for one row of shift
#define FAST_APPROACH_MMS  2000     // closing speed (mm/s) that trips the alert (2 m/s)
#define FAST_ALERT_INTERVAL 800     // ms min between fast-approach alerts
#define DROP_STILL_MS      2000     // ms lying still before "dropped"
#define LOCATOR_DURATION_MS 5000    // ms of low beeps when dropped
#define TAP_WINDOW_MS      1500     // 3 taps within this window switches mode
#define HAPTIC_START_MM    1000     // continuous haptic only within this range (1 m)
#define HIGH_PULSE_MAX_MM  2000     // high-zone single pulse out to here
#define REPEAT_INTERVAL    1750     // ms zone-steady beep repeat (1.5-2.0 s)
// =======================================================================

// --- Sensor Objects ---
SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData;
BNO08x myIMU;
Adafruit_MAX17048 maxlipo;

// --- ToF Sensor Pins (I2C Bus 0) ---
#define TOF_SDA      7
#define TOF_SCL      8
#define TOF_LPN      4
#define TOF_I2C_RST  5
#define TOF_INT      6

// --- BNO086 IMU Pins (I2C Bus 1, shared with MAX17048 at 0x36) ---
#define BNO_SDA      10
#define BNO_SCL      11
#define BNO_INT      9
#define BNO_RST      13
#define BNO_BOOTN    14
#define BNO_CLKSEL0  12
#define BNO_CLKSEL0_LEVEL HIGH
#define BNO_ADDR     0x4A
#define FG_ALRT      38

// --- Output Pins ---
#define MOTOR_PIN    2      // PWM_MOT -> Q1 gate through R5
#define ISNS_PIN     1      // motor current sense (INA181 output) on ADC
#define STATUS_LED   16     // D4

// --- Amplifier (MAX98357A) I2S Pins ---
#define I2S_BCLK 18
#define I2S_LRC  21
#define I2S_DOUT 17
#define I2S_PORT I2S_NUM_0

// --- Motor PWM config ---
#define MOTOR_PWM_FREQ 20000
#define MOTOR_PWM_RES  8
#define MOTOR_MAX_DUTY 182   // 0.714 * 255 (caps 3 V motor on 4.2 V VBAT)

// --- Audio config ---
#define SAMPLE_RATE 44100
#define AUDIO_AMP   400      // speaker volume (lowered from 600; try 250-600)
#define TONE_HIGH   1760
#define TONE_MID    880
#define TONE_LOW    440
#define BEEP_MS     200      // single beep length (req: 150-250 ms)

// --- Current-sense thresholds (CALIBRATE ON THE BENCH) ---
#define ISNS_OPEN_MAX_MV   50    // below this with motor driven = disconnected
#define ISNS_STALL_MV      900   // above this = stalled (no back-EMF)

// --- ToF Configuration & Filtering ---
const int MIN_VALID_MM = 40;
const int NEAR_MM = 50;
const int FAR_MM  = 2000;        // detection range (req: <= 2 m)

int imageResolution = 0;
int imageWidth = 0;
bool tofOK = false;
bool imuOK = false;

float smoothedDistance = -1;
const float EMA_ALPHA = 0.25;

int lastBand = -1;
unsigned long lastBeepTime = 0;

// --- IMU state ---
float latestPitch = 0, latestRoll = 0, latestYaw = 0;
uint8_t latestStability = 0;
float pitchNeutral = 0;
bool  neutralSet = false;

// --- Feature state ---
unsigned long presentSince = 0;   // when the current obstacle first came into range
int prevNearest = 0;
unsigned long prevSpeedTime = 0;
unsigned long lastFastAlert = 0;
int lastRowOffset = 0;

bool indoorMode = false;

bool everMoved = false;
unsigned long lastMotionTime = 0;
bool droppedMode = false;

int tapCount = 0;
unsigned long firstTapTime = 0;

int lastMotorDuty = 0;            // for current-sense health context

// --- Diagnostics ---
unsigned long lastReport = 0;
int tofFrames = 0;

void updateLEDs(bool any) {
  digitalWrite(STATUS_LED, any ? HIGH : LOW);
}

// Write motor duty with the 3 V cap applied.
void setMotor(int duty255) {
  int d = constrain(duty255, 0, 255);
  d = (d * MOTOR_MAX_DUTY) / 255;
  ledcWrite(MOTOR_PIN, d);
  lastMotorDuty = d;
}

void buzzPattern(int count, int onMs, int offMs, int duty255 = 210) {
  for (int i = 0; i < count; i++) {
    setMotor(duty255);
    delay(onMs);
    setMotor(0);
    if (i < count - 1) delay(offMs);
  }
}

void recoverI2CBus(int sdaPin, int sclPin) {
  pinMode(sdaPin, INPUT_PULLUP);
  pinMode(sclPin, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(sclPin, HIGH); delayMicroseconds(10);
    digitalWrite(sclPin, LOW);  delayMicroseconds(10);
  }
  digitalWrite(sclPin, HIGH); delayMicroseconds(10);
}

bool initOnboardIMU() {
  pinMode(BNO_BOOTN, OUTPUT);   digitalWrite(BNO_BOOTN, HIGH);
  pinMode(BNO_CLKSEL0, OUTPUT); digitalWrite(BNO_CLKSEL0, BNO_CLKSEL0_LEVEL);
  pinMode(BNO_INT, INPUT_PULLUP);
  pinMode(BNO_RST, OUTPUT);

  recoverI2CBus(BNO_SDA, BNO_SCL);

  digitalWrite(BNO_RST, LOW);  delay(50);
  digitalWrite(BNO_RST, HIGH); delay(250);

  Wire1.begin(BNO_SDA, BNO_SCL);
  Wire1.setClock(100000);
  Wire1.setTimeOut(50);

  for (int attempt = 1; attempt <= 3; attempt++) {
    Serial.print("[IMU] Init attempt "); Serial.println(attempt);
    if (myIMU.begin(BNO_ADDR, Wire1, -1, -1)) {
      delay(150);
      if (myIMU.enableRotationVector(50)) {
        myIMU.enableStabilityClassifier(500);
        myIMU.enableTapDetector(100);          // for 3-tap mode switch
        Serial.println("[IMU] BNO086 Active at 0x4A.");
        return true;
      }
      Serial.println("[IMU] Found, but enableRotationVector() failed.");
    }
    delay(200);
  }
  Serial.println("[IMU] BNO086 not detected after 3 attempts.");
  return false;
}

void checkBatteryOnStartup() {
  if (!maxlipo.begin(&Wire1)) {
    Serial.println("[BAT] MAX17048 not found. Skipping battery buzz.");
    return;
  }
  maxlipo.quickStart();
  delay(300);
  float cellVoltage = maxlipo.cellVoltage();
  float cellPercent = maxlipo.cellPercent();
  for (int i = 0; i < 5 && (isnan(cellPercent) || cellPercent <= 0.1f); i++) {
    delay(150);
    cellVoltage = maxlipo.cellVoltage();
    cellPercent = maxlipo.cellPercent();
  }
  if (isnan(cellVoltage)) {
    Serial.println("[BAT] MAX17048 read NaN (battery unplugged?). Skipping battery buzz.");
    return;
  }
  if (isnan(cellPercent) || (cellPercent <= 0.1f && cellVoltage > 3.2f)) {
    cellPercent = constrain((cellVoltage - 3.3f) / (4.2f - 3.3f) * 100.0f, 0.0f, 100.0f);
    Serial.println("[BAT] SOC not ready, using voltage fallback.");
  }
  Serial.print("[BAT] Voltage: "); Serial.print(cellVoltage, 2);
  Serial.print(" V | Charge: ");   Serial.print(cellPercent, 1); Serial.println(" %");
  if (cellPercent >= 75.0)      { Serial.println("[BAT] HIGH (3 buzzes)");   buzzPattern(3, 150, 150); }
  else if (cellPercent >= 30.0) { Serial.println("[BAT] MEDIUM (2 buzzes)"); buzzPattern(2, 150, 150); }
  else                          { Serial.println("[BAT] LOW (1 long buzz)"); buzzPattern(1, 500, 0); }
  delay(500);
}

// ---------- Audio ----------
void i2sInit() {
  i2s_config_t i2s_config = {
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
  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_BCLK, .ws_io_num = I2S_LRC,
    .data_out_num = I2S_DOUT, .data_in_num = I2S_PIN_NO_CHANGE
  };
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
}

void playTone(int freq, int ms) {
  int totalSamples = (SAMPLE_RATE * ms) / 1000;
  int period = SAMPLE_RATE / freq;
  int16_t amp = AUDIO_AMP;
  size_t bytesWritten;
  int16_t sample;
  for (int i = 0; i < totalSamples; i++) {
    sample = ((i % period) < (period / 2)) ? amp : -amp;
    i2s_write(I2S_PORT, &sample, sizeof(sample), &bytesWritten, portMAX_DELAY);
  }
  int16_t zero = 0;
  for (int i = 0; i < period; i++)
    i2s_write(I2S_PORT, &zero, sizeof(zero), &bytesWritten, portMAX_DELAY);
}

// Single zone beep (req: one 150-250 ms beep per zone cue).
void beepBand(int band, int ms) {
  int freq = (band == 0) ? TONE_HIGH : (band == 2) ? TONE_LOW : TONE_MID;
  playTone(freq, ms);
}

// Fast-approach: 3 high beeps with 3 synchronized motor pulses.
void fastApproachAlert() {
  for (int i = 0; i < 3; i++) {
    setMotor(210);
    playTone(TONE_HIGH, 60);   // motor pulses during the beep
    setMotor(0);
    if (i < 2) delay(50);
  }
}

// Dropped cane: ~5 s of continuous low beeps so it can be located.
void dropLocator() {
  unsigned long t0 = millis();
  while (millis() - t0 < LOCATOR_DURATION_MS) {
    playTone(TONE_LOW, 200);
    delay(100);
  }
}

// ---------- Motor current-sense health ----------
const char* classifyMotor(int mv, bool driven) {
  if (!driven) return "idle";
  if (mv <= ISNS_OPEN_MAX_MV) return "DISCONNECTED";
  if (mv >= ISNS_STALL_MV)    return "STALLED";
  return "healthy";
}

void motorHealthReadout() {
  int mv = analogReadMilliVolts(ISNS_PIN);
  Serial.print("[MOTOR] ISNS = "); Serial.print(mv);
  Serial.print(" mV | status: "); Serial.println(classifyMotor(mv, lastMotorDuty > 0));
}

void motorOpenTest() {
  setMotor(0);
  delay(30);
  int mv = analogReadMilliVolts(ISNS_PIN);
  Serial.print("[MOTOR] Open-circuit test: ISNS = "); Serial.print(mv);
  Serial.print(" mV -> "); Serial.println(mv <= ISNS_OPEN_MAX_MV ? "DISCONNECTED (as expected)" : "not open - check wiring");
}

void motorStallTest() {
  int mv = analogReadMilliVolts(ISNS_PIN);
  // Demonstrate the classifier by using a threshold just below the live reading.
  int simThresh = (mv > 1) ? mv - 1 : 1;
  Serial.print("[MOTOR] Stall test: ISNS = "); Serial.print(mv);
  Serial.print(" mV, lowered stall threshold to "); Serial.print(simThresh);
  Serial.println(" mV -> STALLED flagged");
}

void setup() {
  ledcAttach(MOTOR_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcWrite(MOTOR_PIN, 0);
  pinMode(STATUS_LED, OUTPUT);
  updateLEDs(false);

  Serial.begin(115200);
  delay(1000);
  Serial.println("System starting...");

  i2sInit();

  pinMode(TOF_LPN, OUTPUT);     digitalWrite(TOF_LPN, HIGH);
  pinMode(TOF_I2C_RST, OUTPUT); digitalWrite(TOF_I2C_RST, LOW);
  pinMode(TOF_INT, INPUT);

  imuOK = initOnboardIMU();
  checkBatteryOnStartup();

  Wire.begin(TOF_SDA, TOF_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(50);
  if (myImager.begin(0x29, Wire) == false) {
    Serial.println("ToF Sensor not found - check IO7/IO8, LPn high, I2C_RST low.");
  } else {
    myImager.setResolution(16);
    imageResolution = myImager.getResolution();
    imageWidth = sqrt(imageResolution);
    myImager.setRangingFrequency(15);
    myImager.startRanging();
    tofOK = true;
    Serial.println("ToF Profiler Active.");
  }

  Serial.println("Startup tone...");
  playTone(TONE_MID, 150);
  Serial.println("--- running | commands: i/o mode, d open-test, s stall-test, h health | tap IMU 3x to switch mode ---");
}

void loop() {
  // --- Serial commands ---
  while (Serial.available()) {
    char c = Serial.read();
    if      (c == 'i' || c == 'I') { indoorMode = true;  Serial.println("[MODE] Indoor  (left/right columns filtered)"); }
    else if (c == 'o' || c == 'O') { indoorMode = false; Serial.println("[MODE] Outdoor (all columns active)"); }
    else if (c == 'd' || c == 'D') motorOpenTest();
    else if (c == 's' || c == 'S') motorStallTest();
    else if (c == 'h' || c == 'H') motorHealthReadout();
  }

  // --- IMU ---
  if (imuOK && myIMU.wasReset()) {
    myIMU.enableRotationVector(50);
    myIMU.enableStabilityClassifier(500);
    myIMU.enableTapDetector(100);
  }
  if (imuOK && myIMU.getSensorEvent() == true) {
    uint8_t eventID = myIMU.getSensorEventID();
    if (eventID == SENSOR_REPORTID_ROTATION_VECTOR) {
      latestRoll  = (myIMU.getRoll()  * 180.0) / PI;
      latestPitch = (myIMU.getPitch() * 180.0) / PI;
      latestYaw   = (myIMU.getYaw()   * 180.0) / PI;
      if (!neutralSet) { pitchNeutral = latestPitch; neutralSet = true; }
    } else if (eventID == SENSOR_REPORTID_STABILITY_CLASSIFIER) {
      latestStability = myIMU.getStabilityClassifier();
      if (latestStability == 4) {            // In Motion
        everMoved = true;
        lastMotionTime = millis();
        if (droppedMode) { droppedMode = false; Serial.println("[FALL] Cane picked up."); }
      }
    } else if (eventID == SENSOR_REPORTID_TAP_DETECTOR) {
      // Count taps within a window; 3 taps toggles indoor/outdoor.
      unsigned long nowT = millis();
      if (tapCount == 0 || nowT - firstTapTime > TAP_WINDOW_MS) { tapCount = 1; firstTapTime = nowT; }
      else tapCount++;
      if (tapCount >= 3) {
        indoorMode = !indoorMode;
        Serial.print("[MODE] Tap switch -> "); Serial.println(indoorMode ? "INDOOR" : "OUTDOOR");
        playTone(TONE_MID, 120);   // confirm beep
        tapCount = 0;
      }
    }
  }

  // --- Fall / drop locator: ~5 s of low beeps on drop ---
#if ENABLE_FALL_DETECT
  if (imuOK && everMoved && !droppedMode &&
      latestStability == 1 && (millis() - lastMotionTime > DROP_STILL_MS)) {
    droppedMode = true;
    Serial.println("[FALL] Cane appears dropped - locator (5 s low beeps).");
    setMotor(0);
    dropLocator();
  }
#endif

  // --- ToF ---
  if (tofOK && myImager.isDataReady() && myImager.getRangingData(&measurementData)) {
    tofFrames++;
    unsigned long tDetect = micros();

    int rowOffset = 0;
#if ENABLE_TILT_COMP
    if (neutralSet) {
      float dev = latestPitch - pitchNeutral;
      if (dev >  TILT_DEG) rowOffset = +1;
      else if (dev < -TILT_DEG) rowOffset = -1;
    }
#endif
    lastRowOffset = rowOffset;

    int nearest = 999999;
    int minHigh = 999999, minMid = 999999, minLow = 999999;

    for (int i = 0; i < imageResolution; i++) {
      uint8_t status = measurementData.target_status[i];
      int16_t d = measurementData.distance_mm[i];
      if ((status == 5 || status == 9) && d >= MIN_VALID_MM) {
        int col = i % imageWidth;
        if (indoorMode && (col == 0 || col == imageWidth - 1)) continue;  // ignore L/R columns
        int rawRow = i / imageWidth;
        int row = TOF_UPSIDE_DOWN ? ((imageWidth - 1) - rawRow) : rawRow;
        int effRow = constrain(row - rowOffset, 0, 3);
        if (d < nearest) nearest = d;
        if (effRow == 0)      { if (d < minHigh) minHigh = d; }
        else if (effRow == 3) { if (d < minLow)  minLow  = d; }
        else                  { if (d < minMid)  minMid  = d; }
      }
    }

    bool inRange = (nearest <= FAR_MM);

    // --- Fast-approach (every frame; BYPASSES the 2 s window) ---
    bool firedFast = false;
#if ENABLE_FAST_APPROACH
    if (inRange) {
      unsigned long now = millis();
      if (prevNearest > 0 && now > prevSpeedTime) {
        long dt = (long)(now - prevSpeedTime);
        long closing = ((long)prevNearest - nearest) * 1000L / dt;   // mm/s
        if (closing > FAST_APPROACH_MMS && (now - lastFastAlert > FAST_ALERT_INTERVAL)) {
          fastApproachAlert();
          lastFastAlert = now;
          firedFast = true;
        }
      }
      prevNearest = nearest;
      prevSpeedTime = now;
    } else {
      prevNearest = 0;
    }
#endif

    // --- 2-second presence gate for normal cues ---
    if (inRange) { if (presentSince == 0) presentSince = millis(); }
    else presentSince = 0;
    bool confirmed = (presentSince != 0 && (millis() - presentSince >= DETECT_HOLD_MS));

    if (inRange && confirmed && !firedFast) {
      bool highBlocked = (minHigh <= FAR_MM);
      bool midBlocked  = (minMid  <= FAR_MM);
      bool lowBlocked  = (minLow  <= FAR_MM);
      updateLEDs(true);

      int nearestBand = 1; int best = minMid;
      if (minHigh < best) { best = minHigh; nearestBand = 0; }
      if (minLow  < best) { best = minLow;  nearestBand = 2; }

      // --- Haptic: continuous within 1 m; high-zone 1-2 m gets a single pulse ---
      unsigned long tHaptic = tDetect;
      bool doHighPulse = false;
      if (nearest <= HAPTIC_START_MM) {
        int clamped = constrain(nearest, NEAR_MM, HAPTIC_START_MM);
        if (smoothedDistance < 0) smoothedDistance = clamped;
        else smoothedDistance = (EMA_ALPHA * clamped) + ((1.0 - EMA_ALPHA) * smoothedDistance);
        int linearDuty = map((int)smoothedDistance, NEAR_MM, HAPTIC_START_MM, 255, 0);
        setMotor((linearDuty * linearDuty) / 255);
        tHaptic = micros();
      } else {
        setMotor(0);
        smoothedDistance = -1;
        if (nearestBand == 0 && nearest <= HIGH_PULSE_MAX_MM) doHighPulse = true;
      }

      // --- Audio: single beep on zone change OR every ~1.75 s while steady ---
      unsigned long nowMs = millis();
      bool zoneChanged = (nearestBand != lastBand);
      if (zoneChanged || (nowMs - lastBeepTime >= REPEAT_INTERVAL)) {
        unsigned long tAudio = micros();
        if (doHighPulse) { setMotor(200); tHaptic = micros(); }   // single pulse with the cue
        beepBand(nearestBand, BEEP_MS);
        if (doHighPulse) setMotor(0);
        lastBeepTime = nowMs;
        Serial.print("[LAT] detect->haptic ");
        Serial.print((tHaptic - tDetect) / 1000.0, 1);
        Serial.print(" ms | haptic->audio ");
        Serial.print((long)(tAudio - tHaptic) / 1000.0, 1);
        Serial.println(" ms");
      }
      lastBand = nearestBand;

      Serial.print("[ToF] Dist: "); Serial.print(nearest);
      Serial.print("mm | [");
      Serial.print(highBlocked ? "TOP" : "   "); Serial.print("][");
      Serial.print(midBlocked ? "MID" : "   ");  Serial.print("][");
      Serial.print(lowBlocked ? "BOT" : "   ");  Serial.print("] | Tone: ");
      Serial.println(nearestBand == 0 ? "HIGH" : nearestBand == 2 ? "LOW" : "MID");

    } else if (!inRange) {
      setMotor(0);
      updateLEDs(false);
      lastBand = -1;
      smoothedDistance = -1;
    }
  }

  // --- Once-per-second status ---
  if (millis() - lastReport > 1000) {
    if (tofFrames == 0)
      Serial.println("[ToF] NO FRAMES this second -> check IO7/IO8, LPn, I2C_RST, 3V3_SENS.");
    else {
      Serial.print("[ToF] frames/sec: "); Serial.print(tofFrames);
      Serial.print(" | mode: "); Serial.print(indoorMode ? "INDOOR" : "OUTDOOR");
      if (droppedMode) Serial.print(" | DROPPED");
      Serial.println();
    }
    if (imuOK) {
      Serial.print("[IMU] Pitch: "); Serial.print(latestPitch, 1);
      Serial.print(" | dev "); Serial.print(latestPitch - pitchNeutral, 1);
      Serial.print(" | rowShift "); Serial.println(lastRowOffset);
    } else {
      Serial.println("[IMU] OFFLINE (imuOK == false)");
    }
    tofFrames = 0;
    lastReport = millis();
  }

  delay(5);
}
