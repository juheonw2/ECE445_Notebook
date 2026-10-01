# Septmeber 26th, 2026
**Author** Juheon Woo

## Objective
Create a schematic for the IMU, MCU, ToF sensor, and the amp (for the speaker)

## Work that was done
- Decided to change the processor from ESP32-S3-MINI-1 to ESP32-S3-WROOM-1-N16 because it was readily available at the E-Shop and has performance benefit (4MB vs 16MB flash memory).
- Created a schematic for the MCU, IMU, ToF sensor, and the amp through KiCad and shared it with Zeead, who is going to bring together his power subsystem into the entire picture and create the PCB.
- Researched datasheets for each parts and followed correct pull-up/down resistor, decoupling capacitor settings.

![Schematic](Schematic.png)

Below are the schematics from the datasheet that were referenced when creating this schematic

![ESP32-S3-WROOM-1](Processor_Screenshot.png)

![ToF Sensor](ToF_Screenshot.png)

![IMU](IMU_Screenshot.png)
