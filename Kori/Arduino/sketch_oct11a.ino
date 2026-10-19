#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>

SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData;

#define SDA_PIN 8
#define SCL_PIN 9

#define MOTOR_LED_PIN 4     // distance is brightness for the motor
#define LED_HIGH 5          // height zone LEDs for the speaker
#define LED_MID  6
#define LED_LOW  7

const int MIN_VALID_MM = 40;   // ignore near field noise (wires in view)
const int NEAR_MM = 50;        // closest we track (full strength)
const int FAR_MM  = 1200;      // beyond this = no obstacle

int imageResolution = 0;
int imageWidth = 0;
bool sensorOK = false;

void setHeight(int row) {
  digitalWrite(LED_HIGH, LOW);
  digitalWrite(LED_MID, LOW);
  digitalWrite(LED_LOW, LOW);
  if (row < 0) return;
  if (row == 0)      digitalWrite(LED_HIGH, HIGH);
  else if (row == 3) digitalWrite(LED_LOW, HIGH);
  else               digitalWrite(LED_MID, HIGH);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("PATH core loop starting...");

  ledcAttach(MOTOR_LED_PIN, 5000, 8);
  pinMode(LED_HIGH, OUTPUT);
  pinMode(LED_MID, OUTPUT);
  pinMode(LED_LOW, OUTPUT);
  setHeight(-1);
  ledcWrite(MOTOR_LED_PIN, 0);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  if (myImager.begin() == false) {
    Serial.println("Sensor not found - check wiring.");
    while (1);
  }
  myImager.setResolution(4 * 4);
  imageResolution = myImager.getResolution();
  imageWidth = sqrt(imageResolution);
  myImager.setRangingFrequency(15);
  myImager.startRanging();
  sensorOK = true;
  Serial.println("Ready. Move an object in front of the sensor.");
}

void loop() {
  if (!sensorOK) return;

  if (myImager.isDataReady() && myImager.getRangingData(&measurementData)) {
    int nearest = 999999;
    int nearestRow = -1;

    for (int i = 0; i < imageResolution; i++) {
      uint8_t status = measurementData.target_status[i];
      int16_t d = measurementData.distance_mm[i];
      if ((status == 5 || status == 9) && d >= MIN_VALID_MM) {
        if (d < nearest) {
          nearest = d;
          nearestRow = i / imageWidth;   // 0 = top row
        }
      }
    }

    if (nearestRow >= 0 && nearest <= FAR_MM) {
      int clamped = constrain(nearest, NEAR_MM, FAR_MM);
      int duty = map(clamped, NEAR_MM, FAR_MM, 255, 0);  // closer = brighter
      ledcWrite(MOTOR_LED_PIN, duty);
      setHeight(nearestRow);

      Serial.print("Obstacle ");
      Serial.print(nearest);
      Serial.print(" mm, row ");
      Serial.print(nearestRow);
      Serial.print(" -> ");
      Serial.print(nearestRow == 0 ? "HIGH" : (nearestRow == 3 ? "LOW" : "MID"));
      Serial.print(", brightness ");
      Serial.println(duty);
    } else {
      ledcWrite(MOTOR_LED_PIN, 0);
      setHeight(-1);
      Serial.println("No obstacle in range");
    }
  }
  delay(100);
}
