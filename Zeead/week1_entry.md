## 9/24/2026

I started the schematic for the power and haptic subsystems in KiCad. I already had the symbols and footprints imported, so today was mostly about wiring things up and picking values.

The power side runs off a single-cell 3.7 V Li-Po through a JST-PH connector. These are the parts I settled on.

- USB-C input with a GCT USB4085 connector and 5.1k pull-downs on CC1 and CC2, so a USB-C charger knows to send 5 V
- USBLC6-2SC6 for ESD protection on the USB lines
- MCP73831 charger, with a 2.0k PROG resistor for 500 mA (I = 1000 V / R_PROG)
- DW01A and 8205A for discrete battery protection (overcharge, overdischarge and short circuit)
- MAX17048 fuel gauge on I2C, so the ESP32 can read battery percentage
- TPS63020 buck-boost for the 3.3 V rail

I decided to route the USB D+ and D- lines to the ESP32-S3 instead of making the port charge-only, because our proposal says we program and debug over native USB.

The protection circuit took me a while to understand. The 8205A FETs sit in the battery's negative lead, so the battery minus (BAT_N) and board ground (GND) are separate nets. The DW01A ground pin has to go to BAT_N, not GND. It needs to measure the actual cell, stay powered after it trips, and sense current through the voltage across the FETs on its CS pin. If BAT_N and GND were the same net, the FETs would be shorted out and the protection would do nothing.

For the TPS63020 I used the datasheet's typical application. Feedback is 0.5 V, so a 560k/100k divider gives 0.5 × (1 + 5.6) = 3.30 V. I also picked 2 × 10 µF in, 3 × 22 µF out, 0.1 µF on VINA, and a 1.5 µH inductor (Coilcraft XFL4020-152).

Next I ran ERC and worked through the errors. Most came from the imported symbols having the wrong pin types. For example, the MCP73831 VBAT pin was marked Output, and that conflicted with the PWR_FLAG on the battery net. I changed those pin types in the symbol library instead of excluding the errors. I also added PWR_FLAGs on VBUS, VBAT, BAT_N and GND, and set up a project footprint library (ECE445.pretty) for all the imported footprints.


I ran a power budget using the current numbers from our proposal. The 3.3 V rail draws about 132 mA (ESP32 80 mA, ToF 40 mA, IMU 10 mA, fuel gauge and pull-ups 2 mA), which is about 0.44 W. The motors run straight off VBAT at about 75 mA each. At 3.7 V that works out to about 176 mA (0.65 W) in typical use and 281 mA (1.04 W) with both motors at full drive. On a 1500 mAh cell that's roughly 8.5 hours typical and 5.3 hours worst case, so we clear the 3-hour requirement either way. I still need to check the real VL53L5CX current, since it may be higher than 40 mA.

Our TA suggested a linear regulator instead of the buck-boost. I compared them. At our load, an LDO averages about 88% efficiency over a discharge, which is basically the same as the buck-boost. It's also quieter, with no switching noise near our millivolt current-sense signal and the ToF sensor, and it needs far fewer parts. The only thing we lose is regulation below about 3.4 V, and we were already planning to shut down there to protect the cell. So I'm switching to the AP2112K-3.3, which the ECE eShop also stocks.

I also went through the eShop parts spreadsheet to see what we could pull from the drawers instead of ordering.

## 9/25/2026

I swapped the buck-boost for the AP2112K-3.3 on the power sheet. I removed the TPS63020, the inductor, the feedback divider and most of the output caps, and reused two 10 µF caps and a 0.1 µF cap around the LDO.

## 9/27/2026

I added an on/off switch. The board goes in a box with the switch on the outside, so the switch connects to the PCB through a 2-pin connector. I put the switch on the LDO's EN pin, not in series with the battery. That way it only carries microamps, the charger can still charge with the device off, and the fuel gauge stays powered so it keeps tracking the battery. I changed the EN pull-down from 1M to 100k and added 0.1 µF on EN, since the switch wires running outside the box can pick up noise.

I had swapped some values earlier to match what the eShop stocks, but I decided not to compromise on datasheet values. I only use a drawer part if it's the same value in a different package. So I changed C1 and C2 back to 4.7 µF, R3 back to 2.0k (500 mA charge), the DW01A VCC resistor back to 100 Ω, and the I2C pull-ups back to 4.7k.

Then I built the haptic subsystem. We're down to one vibration motor now, paired with the speaker Juheon is handling.
- J2 (motor connector) carries VBAT to the motor's + side. The motor's - side goes to the drain of an AO3400A N-MOSFET, used as a low-side switch.
- An SS14FL Schottky sits across the motor as a flyback diode, with its cathode to VBAT.
- PWM from the ESP32 drives the gate through 100 Ω, with a 10k pull-down so the motor stays off during boot and power-up.
- The MOSFET source returns to ground through a 0.2 Ω sense resistor. An INA181A2 (gain 50) amplifies the voltage across it, and a 10k and 0.1 µF RC filter averages out the 20 kHz PWM before the signal reaches the ESP32 ADC.

At 75 mA the sense voltage is 75 mA × 0.2 Ω × 50 = 0.75 V. A stalled motor should read higher and a disconnected motor should read close to 0 V, which covers our fault detection requirement.

## 9/28/2026

I merged my schematic with Juheon's (ESP32-S3-WROOM-1, VL53L5CX, BNO086 and MAX98357A speaker amp). I used hierarchical sheets instead of copy-paste so our reference designators wouldn't collide, then re-annotated the whole design.

A few things had to change to make the two halves work together.
- We had two USB-C connectors, so I removed Juheon's and connected the ESP32 USB pins to mine, which has the ESD protection and feeds the charger.
- The speaker amp was on a +5V rail that doesn't exist on our board, so I moved it to VBAT.
- The fuel gauge moved onto the IMU's I2C bus (HOST_SDA/HOST_SCL), and I removed my duplicate pull-ups.
- The sensors now run off the filtered +3V3_SENS rail (after the ferrite bead) instead of plain +3.3V.
- I added global labels for my signals on the ESP32. ISNS_MOT goes on IO1 (it has to be an ADC1 pin), PWM_MOT on IO2, FG_ALRT on IO38, and USB D+/D- on pins 14 and 13.

Getting ERC to 0 errors and 0 warnings took a while.
- There were leftover I2C labels shorting SDA and SCL to 3.3 V, and +3V3_SENS was spelled with a lowercase v on one sheet.
- The imported BNO086 and MAX98357A symbols had hidden pins stacked on top of each other, plus wrong pin types. I fixed those in the symbol editor, saved them to our own symbol library, and relinked the parts.
- I put no-connect flags on all the unused ESP32 pins.

I also started planning the PCB layout. We're going with 2 layers, about 75 mm wide, a stencil for all the SMD parts, and hand soldering for the through-hole parts. The ToF sensor goes at the board edge, and the ESP32 antenna hangs off the top edge with no copper under it.

## 9/29/2026

I set up net classes and trace widths. Power traces (VBAT, VBUS, BAT_N) are 0.8 mm, the 3.3 V rails are 0.4 mm, the motor and speaker outputs are 0.5 mm, and signals are 0.2 mm. Where a wide trace runs into a small pad, I neck it down near the pad.

Both layers have a GND pour, with the bottom layer kept as unbroken as possible. I also had to fix a git merge I'd left half-finished in our notebook repo.

## 9/30/2026

I routed the board and worked DRC down from 106 errors to 0. These were the main fixes.
- Rerouted a trace that was shorting BNO_CLKSEL0 to HOST_SDA.
- Changed the ESP32's thermal vias from 0.2 mm to 0.3 mm holes, which is the fab minimum.
- Put vias in the fuel gauge's ground pad and changed the pours so SMD pads connect solid instead of through thermal reliefs.
- Allowed solder mask bridging on the fine-pitch parts (U3 and U8).
- Cleaned up dangling tracks and isolated islands in the ground pour.

I swapped the USB-C footprint to KiCad's built-in USB4085 footprint to match the ECE 445 tutorial. That also meant changing the schematic symbol to USB_C_Receptacle_USB2.0_16P, because the shield pins are numbered differently. I lined the connector up with the board edge using the footprint's PCB Edge marker.

I added four test points (VBAT, 3.3V, GND and ISNS_MOT) for our verification tests. I also added silkscreen labels for the connector names with + and - marks, BOOT and RST, the test point names, and our team info. I gave the mounting holes proper references (H1 to H4) and marked them "not in schematic", then got DRC with schematic parity down to 0 errors and 0 warnings.

Finally, I exported the Gerbers and drill files and ran them through JLC's DFM check. The first run flagged a via touching a pad and a through-hole pad too close to an SMD pad, so I fixed both. Everything else it flags is expected, like mask bridging on fine-pitch parts, silkscreen clipped at vias (cosmetic), and the 0.6 mm USB-C shield slots. The final board is 75 × 65 mm, 2 layers.

I then sent the compressed gerber files to the TA for pcb ordering.

## 10/2/2026

I wrote my sections of the design document, which were the power subsystem, the haptic subsystem, physical design, and the battery and current sense tolerance analysis. Writing them made me recheck a lot of numbers.

- The VL53L5CX datasheet gives 313 mW while ranging at 3.3 V, which is about 95 mA typical and up to 130 mA, not the 40 mA we assumed in the proposal. I redid the power budget with the real numbers. Typical draw is now 214.5 mA and worst case is 373 mA.
- The 20% PWM level from the proposal is only about 0.8 V at the motor, which won't start a coin ERM, and full duty on a 4.2 V cell would overdrive a 3 V motor. I changed the strength levels to target motor voltages (3.00, 2.55, 2.10 and 1.65 V) with D = V_target / V_BAT, plus a 30 ms kick at 3 V to get the motor spinning. The firmware does the fault check during that kick, since the duty and the signal are highest there.
- The current reading works out to V = 10 Ω × D × I. With the resistor tolerance, the INA181 offset and gain error, and the ADC error, the worst case is about ±5.4 mA.

We also decided to switch from a Li-Po pouch to an 18650 Li-ion cell. It's the same 3.7 V nominal and 4.2 V full charge, so nothing on the board changes. With 2500 mAh the runtime is about 11.1 hours typical and 5.7 hours worst case. The downside is charging takes 6 to 7 hours at our 500 mA, since the MCP73831 is linear and thermally limits.

## 10/5/2026

I prepped for the design review. I went back over every part I picked so I could explain why it was chosen over the alternatives, like the LDO vs the buck-boost, the DW01A vs the BQ29700, and a discrete motor driver vs a DRV2605. The high-level requirements also got updated to 2.5 m detection with low, medium and high zones, audio and haptic cues within 50 ms of each other, and a 4-hour runtime, which we still clear with the 18650.

## 10/8/2026

I did a full check of the schematic against every datasheet before the first order. Everything on the power and motor sheet matched. A few things on the sensor sheet still need attention.
- The BNO086 has no clock source. CLKSEL0 defaults to the external crystal and there isn't one, so the firmware has to drive CLKSEL0 high or we need to add a 32.768 kHz crystal.
- The VL53L5CX should have 4.7 µF plus 0.1 µF on its supplies, but AVDD only has the 4.7 µF and IOVDD only has the 0.1 µF.
- The sensor pull-ups go to +3.3V instead of +3V3_SENS.

I added two LEDs. D3 is a power LED on the 3.3 V rail through 1.5k, so we can see the switch and LDO are working. D4 is a status LED on IO16 through 1k, so the firmware can blink a heartbeat. I drew both backwards the first time and had to flip them so the cathode faces GND. I also found out D2 only means charging, so it says nothing about whether the board has power.

I reran DFM on the new Gerbers and emailed them to our TA for the first order.

## 10/22/2026

Rev B. My teammate was worried about traces running under the IMU and ToF sensor. They wouldn't really affect the readings, but it's bad practice since it breaks up the ground plane under the parts, so I moved them.
- Rerouted HOST_SCL around U9 instead of under it, and moved the ENV_SDA trace out from under the chip. That trace was also 0.5 mm because I had the width set by hand, so I set everything back to the net class widths.
- Added a custom DRC rule to catch vias in SMD pads, after finding one that slipped through on Rev A. The only one it flags now is the GND via in U11's exposed pad, which is on purpose, so I excluded it with a comment.
- Rerouted the INA181's IN+ straight to the sense resistor pad instead of tapping the motor trace, so it's a proper Kelvin connection.
- U4 and U7 had no courtyards, so I added them to the footprints.
- Moved a bunch of reference labels off vias. Silkscreen-to-hole dangers went from 25 down to 3.

DRC came back clean, DFM showed only the expected footprint and silkscreen items, and I sent Rev B to our TA.

## 10/25/2026

I got ready to assemble. I picked a battery, the US Electronics USE-18650-2600PCBJST, which has a JST-PH plug that goes right into J1. I also checked the part details before soldering.
- The yellow seal on the VL53L5CX is a liner that stays on through reflow and comes off at the end.
- On the DW01A, pin 1 is the bottom left pin with the text upright.
- On the LEDs, I used the diode test on my meter to find the cathode before placing them.

## 10/27/2026

We assembled the board. The SMD parts went through the reflow oven on profile 1 (180 C, ta 120, b 255) for the low-temp paste, and I hand soldered the USB-C connector. Its pins are tiny, so I used lots of flux and dragged solder across each row since I didn't have a fine tip.

Bring-up didn't work at first. VIN on the LDO had 3.7 V but the output was 0 V. EN was 0 V because we didn't have the power switch yet. I put a jumper across J4 and the 3.3 V rail came up. I wired the motor with red to MOTOR + and blue to MOTOR -.

The ESP32 showed up as COM8 but kept disconnecting. The flash was empty, so it kept resetting. I set up Arduino IDE for the ESP32-S3, put it in download mode with BOOT and RST, and flashed an I2C scanner. Uploads work, which means USB data and the ESP32 are good.

## 10/28/2026

The I2C scan found nothing on either bus, so I spent the day debugging.
- My diagnostic sketch showed the ToF SCL line (IO8) reading 0. The line itself was at 2.7 V, so the ESP32 wasn't connected to it. My partner's code used the old breadboard pins (8/9 for the ToF and 7 for the IMU reset), so I put together a pin map from our schematic so we all use the same one.
- I checked continuity from the ESP32 module pins to their resistors. Pin 6 (INT) was open, and I learned you have to probe the module's half-hole, not the board pad, or you only test the trace. I resoldered every pin on the module.
- After that the 3.3 V LED started flashing and USB kept dropping. The bench supply was set to 3.3 V on J1. That's too low for the LDO to regulate, and when it sagged to 2.4 V it hit the DW01A's overdischarge cutoff. Setting it to 3.7 V fixed it.
- IO8 now reads 1, so the resolder fixed the ESP32 side. The ToF bus now gives a clean NACK. Power, LPn and I2C_RST at the sensor are all correct, so the problem is U8 itself, either its orientation or a bad joint under it. Next is to check orientation and reflow it with hot air.
- The host bus (IMU and fuel gauge) still times out even with the BNO held in reset, so that's still open. D2 has also never lit, which I still need to track down.

## 10/29/2026

Rev C, the final board. After how hard the bring-up was, I added test headers so every signal can be checked from one place.
- J8 has GND, SDA, SCL, LPN, I2C_RST, INT, ESP_EN and IO15, a spare GPIO for timing tests.
- J9 has GND and the IMU and fuel gauge lines.
- J5 has GND, the I2S lines, PWM_MOT and MOT_SW.
- I added extra GND pads and silkscreen labels on every header pin.

I couldn't route BOOT to the header without going under the ESP32 pads, so I left it off since the BOOT button pads can be probed directly. I also looked at swapping U8 and U9 for plug-in breakout boards since they're so hard to solder, but kept them on the board for now.

Fixing DRC after the new routing took a few rounds.
- J3 B1, J3 B12 and SW2 had starved thermals, so I set them to solid.
- The new header traces split the bottom ground pour, so I added stitching vias.
- There was a tiny broken +3.3V trace stub.
- I had copied TP3 for the new GND pads, so I added them in the schematic properly instead.

The board is now 80 × 65 mm. DRC and parity are clean, and DFM only shows the same expected items as before. I sent the final Gerbers to our TA for ordering.
