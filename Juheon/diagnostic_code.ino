#include <Wire.h>

// ToF (VL53L5CX) I2C pins
#define TOF_SDA 8
#define TOF_SCL 9

// IMU (BNO086) I2C pins 
#define IMU_SDA 10
#define IMU_SCL 11

void setup() {
  Serial.begin(115200);
  
  // Halt execution until the Serial Monitor is actively opened
  delay(2000);
  
  Serial.println("\n--- Starting Dual I2C Hardware Scan ---");

  // Initialize I2C0 for the ToF sensor
  Wire.begin(TOF_SDA, TOF_SCL);
  
  // Initialize I2C1 for the IMU
  Wire1.begin(IMU_SDA, IMU_SCL);
}

void scanBus(TwoWire& bus, const char* busName) {
  Serial.print("Scanning ");
  Serial.print(busName);
  Serial.println("...");
  
  byte error, address;
  int nDevices = 0;

  for(address = 1; address < 127; address++ ) {
    bus.beginTransmission(address);
    error = bus.endTransmission();

    if (error == 0) {
      Serial.print("  -> SUCCESS: Device found at address 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
      nDevices++;
    } else if (error == 4) {
      Serial.print("  -> ERROR: Unknown error at address 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
    }
  }
  
  if (nDevices == 0) {
    Serial.println("  -> No I2C devices found. Check power, ground, and pull-up resistors.");
  }
  Serial.println();
}

void loop() {
  scanBus(Wire, "I2C0 (ToF Bus - Pins 8/9)");
  scanBus(Wire1, "I2C1 (IMU Bus - Pins 10/11)");
  
  Serial.println("---------------------------------------");
  delay(5000);
}