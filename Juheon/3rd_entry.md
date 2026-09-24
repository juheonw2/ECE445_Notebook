# September 23rd, 2026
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
- Decoupling Caps - 0.1uF and 4.7uF (AVDD to GND)
- Decoupling Cap - 0.1uF (IOVDD to GND)
- Pull up resistor - 47k (INT to 3.3V)
- Pull up resistor - 2.2k (SDA, SCL)
- Ferrite Bead - ~100 ohms at 100MHz (series with AVDD)

## BNO086
- VDD - 3.3V rail
- GND - GND
- PS0 & PS1 - GND
- SCL & SDA - ESP32-S3
- SA0 - GND or 3.3V depending on the address
- INT - ESP32 GPIO
- RSTN - ESP32 GPIO
- BOOTN → 10kΩ pull-up to 3.3V, also wired to a spare ESP32 GPIO so it can trigger DFU in software
- Regulator Cap - 0.1uF (CAP to GND)
- Decoupling Caps - 0.1uF (VDD, VDDIO)
- Pull-up Resistors - 2.2k (SDA, SCL)
- Pull-up Resistor - 10k (BOOTN to 3.3V)
- Pull up Resistor - 10k (RSTN to 3.3V)
- Direct wiring - CLKSEL0 to 3.3V
