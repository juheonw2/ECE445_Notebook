# September 22nd, 2026
**Author** Juheon Woo

## Objective
For this session, the objective was to figure out the ToF sensor(VL53L5CX) - Processor(ESP32-S3-MINI-1) and IMU(BNO086) - Processor(ESP32-S3-MINI-1) wiring and pinouts for schematic and PCB design.

## What was done

## VL53L5CX
- AVDD (Analog power) - 3.3V rail
- IOVDD (Digital power) - 3.3V rail
- GND & THERMALPAD - GND
- SCL & SDA - ESP32-S3 I2C0 (external pull up 2.2k)
- INT - interrupt connect to esp32 GPIO (47k pull up to 3.3V)
- LPn - Connect to GPIO or 3.3V with 47k pull up
- I2C_RST - GND via 47k pull down

## BNO086
- VDD - 3.3V rail
- GND - GND
- PS0 & PS1 - GND
- SCL & SDA - ESP32-S3
- SA0 - GND or 3.3V depending on the address
- INT - ESP32 GPIO
- RSTN - ESP32 GPIO
- BOOTN → 10kΩ pull-up to 3.3V, and ideally also wired to a spare ESP32 GPIO so you can trigger DFU in software rather than needing rework.
