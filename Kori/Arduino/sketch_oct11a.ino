/*
 * PATH - Proximity Awareness Through Haptics
 * Breadboard firmware - v4
 *
 * Working core: ToF ranging, IMU, motor PWM, I2S speaker (low/mid/high beeps).
 * v3 features: accuracy filter, tilt compensation, fast-approach alert.
 * v4 adds:
 *   4. FALL / DROP LOCATOR - if the cane has been in motion and then lies still
 *      (IMU "On Table/Resting") for > DROP_STILL_MS, a distinct warble plays
 *      every LOCATOR_INTERVAL until it's moved again, so a dropped cane can be
 *      found. Armed only after the cane has moved at least once (so a cane
 *      sitting on the bench at boot won't nag).
 *   5. INDOOR / OUTDOOR MODE - type 'i' or 'o' in the Serial Monitor. Indoor
 *      mode ignores the top ToF row to filter out the ceiling. Default outdoor.
 *   6. SIZE ESTIMATE - counts how many zones the nearest object fills
 *      (small/med/large); reported over serial and the beep length scales with
 *      size (bigger object = longer beep).
 *
 * Feature flags and tunables are grouped below. Pin map (breadboard):
 * ToF 8/9 | IMU 15/16 + INT 11 RST 12 WAK 13 | motor 4 | LEDs 5/6/7 |
 * I2S DIN 17 BCLK 18 LRC 3 | amp SD->3V3, Vin->5V.
 */

#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "SparkFun_BNO08x_Arduino_Library.h"
#include <driver/i2s.h>

// ===================== FEATURE SWITCHES =====================
#define ENABLE_TILT_COMP     1
#define ENABLE_FAST_APPROACH 1
#define ENABLE_FALL_DETECT   1
#define CONFIRM_FRAMES       2      // frames an obstacle must persist before acting

#define TILT_DEG            7.5     // pitch deviation (deg) for one row of shift
#define FAST_APPROACH_MMS   1000    // closing speed (mm/s) that trips the alert
#define FAST_ALERT_INTERVAL 800     // ms min between fast-approach alerts
#define DROP_STILL_MS       2000    // ms lying still before "dropped"
#define LOCATOR_INTERVAL    3000    // ms between locator warbles while dropped
#define SIZE_TOL            250      // mm tolerance for counting a target's zones
// ===========================================================

// --- Sensor Objects ---
SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData;
BNO08x myIMU;

// --- ToF Sensor Pins (I2C Bus 0) ---
#define TOF_SDA 8
#define TOF_SCL 9

// --- BNO086 IMU Pins (I2C Bus 1) ---
#define BNO_SDA 15
#define BNO_SCL 16
#define BNO_INT 11
#define BNO_RST 12
#define BNO_WAK 13

// --- Output Pins ---
#define MOTOR_PIN 4
#define LED_HIGH  5
#define LED_MID   6
#define LED_LOW   7

// --- Amplifier (MAX98357A) I2S Pins ---
#define I2S_BCLK 18
#define I2S_LRC  3
#define I2S_DOUT 17
#define I2S_PORT I2S_NUM_0

// --- Motor PWM config ---
#define MOTOR_PWM_FREQ 20000
#define MOTOR_PWM_RES  8

// --- Audio config ---
#define SAMPLE_RATE 44100
#define TONE_HIGH 1760
#define TONE_MID   880
#define TONE_LOW   440
#define BEEP_MS    90
#define BEEP_GAP_MS 70
#define MIN_BEEP_INTERVAL 400

// --- ToF Configuration & Filtering ---
const int MIN_VALID_MM = 40;
const int NEAR_MM = 50;
const int FAR_MM  = 2500;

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
int presentCount = 0;
int prevNearest = 0;
unsigned long prevSpeedTime = 0;
unsigned long lastFastAlert = 0;
int lastRowOffset = 0;

bool indoorMode = false;

bool everMoved = false;
unsigned long lastMotionTime = 0;
bool droppedMode = false;
unsigned long lastLocator = 0;

// --- Diagnostics ---
unsigned long lastReport = 0;
int tofFrames = 0;

void updateLEDs(bool high, bool mid, bool low) {
  digitalWrite(LED_HIGH, high ? HIGH : LOW);
  digitalWrite(LED_MID,  mid  ? HIGH : LOW);
  digitalWrite(LED_LOW,  low  ? HIGH : LOW);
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
    .bck_io_num = I2S_BCLK,
    .ws_io_num = I2S_LRC,
    .data_out_num = I2S_DOUT,
    .data_in_num = I2S_PIN_NO_CHANGE
  };
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
}

void playTone(int freq, int ms) {
  int totalSamples = (SAMPLE_RATE * ms) / 1000;
  int period = SAMPLE_RATE / freq;
  int16_t amp = 8000;
  size_t bytesWritten;
  int16_t sample;
  for (int i = 0; i < totalSamples; i++) {
    sample = ((i % period) < (period / 2)) ? amp : -amp;
    i2s_write(I2S_PORT, &sample, sizeof(sample), &bytesWritten, portMAX_DELAY);
  }
  int16_t zero = 0;
  for (int i = 0; i < period; i++) {
    i2s_write(I2S_PORT, &zero, sizeof(zero), &bytesWritten, portMAX_DELAY);
  }
}

// Height-band cue; ms sets beep length (used to encode object size).
void beepBand(int band, int ms) {
  int freq = (band == 0) ? TONE_HIGH : (band == 2) ? TONE_LOW : TONE_MID;
  playTone(freq, ms);
  if (band == 0 || band == 2) {
    delay(BEEP_GAP_MS);
    playTone(freq, ms);
  }
}

// Fast-approach alert: three quick high beeps.
void fastApproachBeep() {
  for (int i = 0; i < 3; i++) { playTone(TONE_HIGH, 50); delay(40); }
}

// Dropped-cane locator: a low-high-low warble, distinct from obstacle cues.
void locatorPattern() {
  playTone(TONE_LOW, 80);  delay(50);
  playTone(TONE_HIGH, 80); delay(50);
  playTone(TONE_LOW, 80);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("System starting...");

  ledcAttach(MOTOR_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  pinMode(LED_HIGH, OUTPUT);
  pinMode(LED_MID, OUTPUT);
  pinMode(LED_LOW, OUTPUT);
  updateLEDs(false, false, false);
  ledcWrite(MOTOR_PIN, 0);

  i2sInit();

  pinMode(BNO_WAK, OUTPUT);
  digitalWrite(BNO_WAK, LOW);
  pinMode(BNO_RST, OUTPUT);
  digitalWrite(BNO_RST, LOW);
  delay(50);
  digitalWrite(BNO_RST, HIGH);
  delay(150);

  Wire.begin(TOF_SDA, TOF_SCL);
  Wire.setClock(400000);
  Wire1.begin(BNO_SDA, BNO_SCL);
  Wire1.setClock(400000);

  if (myImager.begin(0x29, Wire) == false) {
    Serial.println("ToF Sensor not found - check pins 8/9 wiring.");
  } else {
    myImager.setResolution(16);
    imageResolution = myImager.getResolution();
    imageWidth = sqrt(imageResolution);
    myImager.setRangingFrequency(15);
    myImager.startRanging();
    tofOK = true;
    Serial.println("ToF Profiler Active.");
  }

  if (myIMU.begin(0x4B, Wire1, BNO_INT, BNO_RST) == false) {
    Serial.println("BNO086 not detected. Check pins 15/16 wiring.");
  } else {
    myIMU.enableRotationVector(50);
    myIMU.enableStabilityClassifier(500);
    imuOK = true;
    Serial.println("BNO086 Active.");
  }

  Serial.println("Startup tone...");
  playTone(TONE_MID, 150);
  Serial.println("--- running | type 'i'=indoor 'o'=outdoor | hold level 1s to set tilt neutral ---");
}

void loop() {
  // --- Serial command: indoor/outdoor toggle ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'i' || c == 'I') { indoorMode = true;  Serial.println("[MODE] Indoor  (top row / ceiling filtered)"); }
    else if (c == 'o' || c == 'O') { indoorMode = false; Serial.println("[MODE] Outdoor (all rows active)"); }
  }

  // --- IMU (read + store; capture neutral pitch once) ---
  if (imuOK && myIMU.wasReset()) {
    myIMU.enableRotationVector(50);
    myIMU.enableStabilityClassifier(500);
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
    }
  }

  // --- Fall / drop locator ---
#if ENABLE_FALL_DETECT
  if (imuOK && everMoved && !droppedMode &&
      latestStability == 1 && (millis() - lastMotionTime > DROP_STILL_MS)) {
    droppedMode = true;
    lastLocator = 0;   // beep immediately
    Serial.println("[FALL] Cane appears dropped - locator active.");
  }
  if (droppedMode && (millis() - lastLocator > LOCATOR_INTERVAL)) {
    locatorPattern();
    lastLocator = millis();
  }
#endif

  // --- ToF ---
  if (tofOK && myImager.isDataReady() && myImager.getRangingData(&measurementData)) {
    tofFrames++;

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
        int row = i / imageWidth;
        int effRow = constrain(row - rowOffset, 0, 3);
        if (indoorMode && effRow == 0) continue;   // ceiling filter
        if (d < nearest) nearest = d;
        if (effRow == 0)      { if (d < minHigh) minHigh = d; }
        else if (effRow == 3) { if (d < minLow)  minLow  = d; }
        else                  { if (d < minMid)  minMid  = d; }
      }
    }

    bool inRange = (nearest <= FAR_MM);

    if (inRange) { if (presentCount < 1000) presentCount++; }
    else presentCount = 0;
    bool confirmed = (presentCount >= CONFIRM_FRAMES);

    if (inRange && confirmed) {
      bool highBlocked = (minHigh <= FAR_MM);
      bool midBlocked  = (minMid  <= FAR_MM);
      bool lowBlocked  = (minLow  <= FAR_MM);
      updateLEDs(highBlocked, midBlocked, lowBlocked);

      int clamped = constrain(nearest, NEAR_MM, FAR_MM);
      if (smoothedDistance < 0) smoothedDistance = clamped;
      else smoothedDistance = (EMA_ALPHA * clamped) + ((1.0 - EMA_ALPHA) * smoothedDistance);

      int linearDuty = map((int)smoothedDistance, NEAR_MM, FAR_MM, 255, 0);
      int motorDuty = (linearDuty * linearDuty) / 255;
      ledcWrite(MOTOR_PIN, motorDuty);

      // --- Size estimate: how many zones belong to the nearest target ---
      int sizeZones = 0;
      for (int i = 0; i < imageResolution; i++) {
        uint8_t status = measurementData.target_status[i];
        int16_t d = measurementData.distance_mm[i];
        if ((status == 5 || status == 9) && d >= MIN_VALID_MM) {
          int row = i / imageWidth;
          int effRow = constrain(row - rowOffset, 0, 3);
          if (indoorMode && effRow == 0) continue;
          if (abs((int)d - nearest) <= SIZE_TOL) sizeZones++;
        }
      }
      int sizeClass = (sizeZones >= 6) ? 2 : (sizeZones >= 3) ? 1 : 0;  // 0 S,1 M,2 L
      int beepLen = (sizeClass == 2) ? (BEEP_MS * 2)
                  : (sizeClass == 1) ? ((BEEP_MS * 3) / 2) : BEEP_MS;

      // Fast-approach
      bool firedFast = false;
#if ENABLE_FAST_APPROACH
      unsigned long now = millis();
      if (prevNearest > 0 && now > prevSpeedTime) {
        long dt = (long)(now - prevSpeedTime);
        long closing = ((long)prevNearest - nearest) * 1000L / dt;   // mm/s
        if (closing > FAST_APPROACH_MMS && (now - lastFastAlert > FAST_ALERT_INTERVAL)) {
          fastApproachBeep();
          lastFastAlert = now;
          firedFast = true;
        }
      }
      prevNearest = nearest;
      prevSpeedTime = now;
#endif

      // Height-band cue on band change (suppressed while dropped or just after a fast alert)
      int nearestBand = 1; int best = minMid;
      if (minHigh < best) { best = minHigh; nearestBand = 0; }
      if (minLow  < best) { best = minLow;  nearestBand = 2; }
      if (!firedFast && !droppedMode &&
          nearestBand != lastBand && (millis() - lastBeepTime > MIN_BEEP_INTERVAL)) {
        beepBand(nearestBand, beepLen);
        lastBeepTime = millis();
      }
      lastBand = nearestBand;

      Serial.print("[ToF] Dist: ");
      Serial.print((int)smoothedDistance);
      Serial.print("mm | [");
      Serial.print(highBlocked ? "TOP" : "   ");
      Serial.print("][");
      Serial.print(midBlocked ? "MID" : "   ");
      Serial.print("][");
      Serial.print(lowBlocked ? "BOT" : "   ");
      Serial.print("] | Tone: ");
      Serial.print(nearestBand == 0 ? "HIGH" : nearestBand == 2 ? "LOW" : "MID");
      Serial.print(" | Size: ");
      Serial.print(sizeClass == 2 ? "L" : sizeClass == 1 ? "M" : "S");
      Serial.print("("); Serial.print(sizeZones); Serial.print(")");
      if (firedFast) Serial.print("  <<FAST APPROACH>>");
      Serial.println();

    } else {
      smoothedDistance = -1;
      ledcWrite(MOTOR_PIN, 0);
      updateLEDs(false, false, false);
      lastBand = -1;
      prevNearest = 0;
    }
  }

  // --- Once-per-second status ---
  if (millis() - lastReport > 1000) {
    if (tofFrames == 0)
      Serial.println("[ToF] NO FRAMES this second -> check pins 8/9, 3V3, GND.");
    else {
      Serial.print("[ToF] frames/sec: "); Serial.print(tofFrames);
      Serial.print(" | mode: "); Serial.print(indoorMode ? "INDOOR" : "OUTDOOR");
      if (droppedMode) Serial.print(" | DROPPED");
      Serial.println();
    }
    if (imuOK) {
      Serial.print("[IMU] Pitch: "); Serial.print(latestPitch, 1);
      Serial.print(" (dev "); Serial.print(latestPitch - pitchNeutral, 1);
      Serial.print(", rowShift "); Serial.print(lastRowOffset); Serial.println(")");
    }
    tofFrames = 0;
    lastReport = millis();
  }

  delay(5);
}
