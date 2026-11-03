#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "SparkFun_BNO08x_Arduino_Library.h"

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
#define MOTOR_LED_PIN 4     
#define LED_HIGH 5          
#define LED_MID  6
#define LED_LOW  7

// --- ToF Configuration & Filtering ---
const int MIN_VALID_MM = 40;   
const int NEAR_MM = 50;        
const int FAR_MM  = 1000;      

int imageResolution = 0;
int imageWidth = 0;
bool tofOK = false;
bool imuOK = false;

float smoothedDistance = -1; 
const float EMA_ALPHA = 0.25; 
unsigned long lastImuWarning = 0;

void updateLEDs(bool high, bool mid, bool low) {
  digitalWrite(LED_HIGH, high ? HIGH : LOW);
  digitalWrite(LED_MID,  mid  ? HIGH : LOW);
  digitalWrite(LED_LOW,  low  ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("System starting...");

  // 1. Setup Output Pins
  ledcAttach(MOTOR_LED_PIN, 5000, 8);
  pinMode(LED_HIGH, OUTPUT);
  pinMode(LED_MID, OUTPUT);
  pinMode(LED_LOW, OUTPUT);
  updateLEDs(false, false, false);
  ledcWrite(MOTOR_LED_PIN, 0);

  // 2. Hard Reset the BNO086 & Keep it Awake
  pinMode(BNO_WAK, OUTPUT);
  digitalWrite(BNO_WAK, LOW); 

  pinMode(BNO_RST, OUTPUT);
  digitalWrite(BNO_RST, LOW);  // Power down the IMU
  delay(50);
  digitalWrite(BNO_RST, HIGH); // Boot it up fresh
  delay(150);                  // Give it plenty of time to stabilize

  // 3. Setup the Two I2C Buses
  Wire.begin(TOF_SDA, TOF_SCL);     
  Wire.setClock(400000);
  Wire1.begin(BNO_SDA, BNO_SCL);    
  Wire1.setClock(400000);

  // 4. Initialize ToF (VL53L5CX)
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

  // 5. Initialize IMU (BNO086) 
  if (myIMU.begin(0x4B, Wire1, BNO_INT, BNO_RST) == false) {
    Serial.println("BNO086 not detected. Check pins 15/16 wiring.");
  } else {
    myIMU.enableRotationVector(50); 
    myIMU.enableStabilityClassifier(500); 
    imuOK = true;
    Serial.println("BNO086 Active.");
  }
}

void loop() {
  // --- 1. PROCESS IMU (BNO086) DATA ---
  if (imuOK && myIMU.wasReset()) {
    Serial.print("[IMU] Sensor reset detected. Re-enabling reports... ");
    myIMU.enableRotationVector(50);
    myIMU.enableStabilityClassifier(500);
    Serial.println("Done.");
  }

  // Debug: Warn if the INT pin is stuck HIGH (meaning the sensor isn't firing)
  if (imuOK && digitalRead(BNO_INT) == HIGH) {
    if (millis() - lastImuWarning > 3000) {
      Serial.println("[WARNING] IMU INT pin (11) is stuck HIGH. The sensor is not signaling data ready.");
      lastImuWarning = millis();
    }
  }

  if (imuOK && myIMU.getSensorEvent() == true) {
    uint8_t eventID = myIMU.getSensorEventID();

    if (eventID == SENSOR_REPORTID_ROTATION_VECTOR) {
      float roll = (myIMU.getRoll() * 180.0) / PI;
      float pitch = (myIMU.getPitch() * 180.0) / PI;
      float yaw = (myIMU.getYaw() * 180.0) / PI;

      Serial.print("[IMU] Pitch: "); Serial.print(pitch, 1);
      Serial.print(" | Roll: "); Serial.print(roll, 1);
      Serial.print(" | Yaw: "); Serial.println(yaw, 1); 
    }
    else if (eventID == SENSOR_REPORTID_STABILITY_CLASSIFIER) {
      uint8_t stability = myIMU.getStabilityClassifier();
      Serial.print(">>> [IMU] Movement Status: ");
      if (stability == 1) Serial.println("On Table (Resting) <<<");
      else if (stability == 2) Serial.println("Stationary <<<");
      else if (stability == 3) Serial.println("Stable <<<");
      else if (stability == 4) Serial.println("In Motion! <<<");
      else Serial.println("Unknown <<<");
    }
  }

  // --- 2. PROCESS ToF (VL53L5CX) DATA ---
  if (tofOK && myImager.isDataReady() && myImager.getRangingData(&measurementData)) {
    int nearest = 999999;
    int minHigh = 999999, minMid  = 999999, minLow  = 999999;

    for (int i = 0; i < imageResolution; i++) {
      uint8_t status = measurementData.target_status[i];
      int16_t d = measurementData.distance_mm[i];
      
      if ((status == 5 || status == 9) && d >= MIN_VALID_MM) {
        int row = i / imageWidth;
        
        if (d < nearest) nearest = d;
        if (row == 0) { if (d < minHigh) minHigh = d; } 
        else if (row == 3) { if (d < minLow) minLow = d; } 
        else { if (d < minMid) minMid = d; }
      }
    }

    if (nearest <= FAR_MM) {
      bool highBlocked = (minHigh <= FAR_MM);
      bool midBlocked  = (minMid <= FAR_MM);
      bool lowBlocked  = (minLow <= FAR_MM);
      updateLEDs(highBlocked, midBlocked, lowBlocked);

      int clamped = constrain(nearest, NEAR_MM, FAR_MM);
      if (smoothedDistance < 0) smoothedDistance = clamped; 
      else smoothedDistance = (EMA_ALPHA * clamped) + ((1.0 - EMA_ALPHA) * smoothedDistance);

      // Gamma-corrected brightness for the LED
      int linearDuty = map((int)smoothedDistance, NEAR_MM, FAR_MM, 255, 0);
      int eyeDuty = (linearDuty * linearDuty) / 255;
      ledcWrite(MOTOR_LED_PIN, eyeDuty);

      Serial.print("[ToF] Dist: ");
      Serial.print((int)smoothedDistance);
      Serial.print("mm | Profile: [");
      Serial.print(highBlocked ? "TOP" : "   ");
      Serial.print("] [");
      Serial.print(midBlocked ? "MID" : "   ");
      Serial.print("] [");
      Serial.print(lowBlocked ? "BOT" : "   ");
      Serial.println("]");
      
    } else {
      smoothedDistance = -1; 
      ledcWrite(MOTOR_LED_PIN, 0);
      updateLEDs(false, false, false);
      Serial.println("[ToF] No obstacle in range");
    }
  }
  
  delay(5);
}