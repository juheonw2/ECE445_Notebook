#include <Wire.h>
#include <driver/i2s.h>

// ToF (VL53L5CX) I2C pins
#define TOF_SDA 8
#define TOF_SCL 9

// IMU (BNO086) I2C pins 
#define IMU_SDA 10
#define IMU_SCL 11

// Amplifier (MAX98357A) I2S pins
#define I2S_BCLK 18
#define I2S_LRC  21
#define I2S_DOUT 17

#define I2S_PORT I2S_NUM_0

void setup() {
  Serial.begin(115200);
  delay(2000);
  
  Serial.println("\n--- Starting Hardware Diagnostic ---");

  // Initialize I2C buses
  Wire.begin(TOF_SDA, TOF_SCL);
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
      Serial.print("  -> SUCCESS: Device found at 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
      nDevices++;
    } else if (error == 4) {
      Serial.print("  -> ERROR: Unknown error at 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
    }
  }
  if (nDevices == 0) Serial.println("  -> No I2C devices found.");
  Serial.println();
}

void testI2SAmp() {
  Serial.println("Testing I2S Amplifier... (Listen for beep)");
  
  // Configure I2S peripheral
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = 44100,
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

  // Generate a crude square wave (beep)
  int sample_rate = 44100;
  int freq = 440; // 440Hz tone
  int period = sample_rate / freq;
  int16_t sample_val = 10000; // Volume amplitude (max is 32767)
  
  size_t bytes_written;
  int16_t sample;
  
  // Play tone for 1 second
  for(int i = 0; i < sample_rate; i++) {
    if ((i % period) < (period / 2)) {
      sample = sample_val;
    } else {
      sample = -sample_val;
    }
    i2s_write(I2S_PORT, &sample, sizeof(sample), &bytes_written, portMAX_DELAY);
  }
  
  // Clean up driver
  i2s_driver_uninstall(I2S_PORT);
  Serial.println("I2S Test Complete.");
}

void loop() {
  scanBus(Wire, "I2C0 (ToF Bus - Pins 8/9)");
  scanBus(Wire1, "I2C1 (IMU Bus - Pins 10/11)");
  
  testI2SAmp();
  
  Serial.println("---------------------------------------");
  delay(5000);
}