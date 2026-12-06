# Zeead Sowelam Lab Notebook (ECE 445 Fall 2026, Team 26, PATH)

## Project overview (main ideas from our proposal)

PATH (Proximity Awareness Through Haptics) is an attachment for a standard white cane. A cane only finds what it touches at ground level, so it misses obstacles at waist and head height, like branches, signs and open cabinets. PATH adds a forward-facing time-of-flight (ToF) sensor that sees obstacles ahead at several heights. An IMU tracks how the cane is tilted. An ESP32-S3 turns the readings into feedback the user doesn't need to see. A vibration motor gets stronger as an obstacle gets closer, and a speaker plays a tone for the obstacle's height. Everything runs from a rechargeable battery charged over USB-C.

My part of the project is the power subsystem (charging, battery protection, fuel gauge and the 3.3 V rail) and the haptic subsystem (motor drive and current sensing). I also merged the team schematic and laid out every PCB revision. Juheon owns the sensing and processor subsystems and Kori led the breadboard prototype. Figure 1 is our block diagram.

![Fig. 1 Block diagram](../Juheon/blockdiagram.png)

**Fig. 1** PATH block diagram (from our proposal and design document).

## 9/24/2026

**Objective.** Start the power and haptic schematics and choose the main parts.

I started the schematic for the power and haptic subsystems in KiCad. I already had the symbols and footprints imported, so today was mostly about wiring things up and picking values.

The power side runs off a single-cell 3.7 V Li-Po through a JST-PH connector. These are the parts I settled on.

- USB-C input with a GCT USB4085 connector and 5.1k pull-downs on CC1 and CC2, so a USB-C charger knows to send 5 V
- USBLC6-2SC6 for ESD protection on the USB lines
- MCP73831 charger, with a 2.0k PROG resistor for 500 mA (Eq. 1) [3]
- DW01A and 8205A for discrete battery protection (overcharge, overdischarge and short circuit)
- MAX17048 fuel gauge on I2C, so the ESP32 can read battery percentage
- TPS63020 buck-boost for the 3.3 V rail

**Eq. 1** I_REG = 1000 V / R_PROG = 1000 V / 2.0 kΩ = 500 mA [3]

I decided to route the USB D+ and D- lines to the ESP32-S3 instead of making the port charge-only, because our proposal says we program and debug over native USB.

The protection circuit took me a while to understand. The 8205A FETs sit in the battery's negative lead, so the battery minus (BAT_N) and board ground (GND) are separate nets. The DW01A ground pin has to go to BAT_N, not GND. It needs to measure the actual cell, stay powered after it trips, and sense current through the voltage across the FETs on its CS pin. If BAT_N and GND were the same net, the FETs would be shorted out and the protection would do nothing.

For the TPS63020 I used the datasheet's typical application. Feedback is 0.5 V, so a 560k/100k divider gives 3.30 V (Eq. 2) [8].

**Eq. 2** V_OUT = V_FB × (1 + R_top / R_bottom) = 0.5 V × (1 + 560k / 100k) = 3.30 V

 I also picked 2 × 10 µF in, 3 × 22 µF out, 0.1 µF on VINA, and a 1.5 µH inductor (Coilcraft XFL4020-152).

Next I ran ERC and worked through the errors. Most came from the imported symbols having the wrong pin types. For example, the MCP73831 VBAT pin was marked Output, and that conflicted with the PWR_FLAG on the battery net. I changed those pin types in the symbol library instead of excluding the errors. I also added PWR_FLAGs on VBUS, VBAT, BAT_N and GND, and set up a project footprint library (ECE445.pretty) for all the imported footprints.

I ran a power budget using the current numbers from our proposal. The 3.3 V rail draws about 132 mA (ESP32 80 mA, ToF 40 mA, IMU 10 mA, fuel gauge and pull-ups 2 mA), which is about 0.44 W. The motors run straight off VBAT at about 75 mA each. At 3.7 V that works out to about 176 mA (0.65 W) in typical use and 281 mA (1.04 W) with both motors at full drive. On a 1500 mAh cell that's roughly 8.5 hours typical and 5.3 hours worst case (Eq. 3), so we clear the 3-hour requirement either way.

**Eq. 3** t_run = C_battery / I_avg = 1500 mAh / 176 mA ≈ 8.5 h (typical), 1500 mAh / 281 mA ≈ 5.3 h (worst case)
 I still need to check the real VL53L5CX current, since it may be higher than 40 mA.

Our TA suggested a linear regulator instead of the buck-boost. I compared them. At our load, an LDO averages about 88% efficiency over a discharge, which is basically the same as the buck-boost. It's also quieter, with no switching noise near our millivolt current-sense signal and the ToF sensor, and it needs far fewer parts. The only thing we lose is regulation below about 3.4 V, and we were already planning to shut down there to protect the cell. So I'm switching to the AP2112K-3.3, which the ECE eShop also stocks.

I also went through the eShop parts spreadsheet to see what we could pull from the drawers instead of ordering.

## 9/25/2026

**Objective.** Replace the buck-boost with an LDO on the power sheet.

I swapped the buck-boost for the AP2112K-3.3 on the power sheet. I removed the TPS63020, the inductor, the feedback divider and most of the output caps, and reused two 10 µF caps and a 0.1 µF cap around the LDO.

## 9/27/2026

**Objective.** Add the power switch, restore datasheet values, and build the haptic circuit.

I added an on/off switch. The board goes in a box with the switch on the outside, so the switch connects to the PCB through a 2-pin connector. I put the switch on the LDO's EN pin, not in series with the battery. That way it only carries microamps, the charger can still charge with the device off, and the fuel gauge stays powered so it keeps tracking the battery. I changed the EN pull-down from 1M to 100k and added 0.1 µF on EN, since the switch wires running outside the box can pick up noise.

I had swapped some values earlier to match what the eShop stocks, but I decided not to compromise on datasheet values. I only use a drawer part if it's the same value in a different package. So I changed C1 and C2 back to 4.7 µF, R3 back to 2.0k (500 mA charge), the DW01A VCC resistor back to 100 Ω, and the I2C pull-ups back to 4.7k.

Then I built the haptic subsystem. We're down to one vibration motor now, paired with the speaker Juheon is handling.
- J2 (motor connector) carries VBAT to the motor's + side. The motor's - side goes to the drain of an AO3400A N-MOSFET, used as a low-side switch.
- An SS14FL Schottky sits across the motor as a flyback diode, with its cathode to VBAT.
- PWM from the ESP32 drives the gate through 100 Ω, with a 10k pull-down so the motor stays off during boot and power-up.
- The MOSFET source returns to ground through a 0.2 Ω sense resistor. An INA181A2 (gain 50) amplifies the voltage across it, and a 10k and 0.1 µF RC filter averages out the 20 kHz PWM before the signal reaches the ESP32 ADC.

At 75 mA the sense voltage is 0.75 V (Eq. 4) [15]. A stalled motor should read higher and a disconnected motor should read close to 0 V, which covers our fault detection requirement. Figure 2 shows the finished power and motor sheet.

**Eq. 4** V_ISNS = I_motor × R_sense × G = 75 mA × 0.2 Ω × 50 = 0.75 V

![Fig. 2 Power and haptic schematic](schematic_power_haptic.png)

**Fig. 2** My power and haptic schematic sheet (Rev A). Top row is the USB-C input, ESD protection and charger. The middle row is battery protection, the fuel gauge and the 3.3 V LDO with the power switch on EN. The bottom row is the motor drive and current sense.

## 9/28/2026

**Objective.** Merge my schematic with Juheon's and get ERC clean.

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

I also started planning the PCB layout. We're going with 2 layers, about 75 mm wide, a stencil for all the SMD parts, and hand soldering for the through-hole parts. The ToF sensor goes at the board edge, and the ESP32 antenna hangs off the top edge with no copper under it. Figure 3 is the floor plan I sketched, and Figure 4 is the first placement with the ratsnest.

![Fig. 3 PCB floor plan](PCB%20design.png)

**Fig. 3** PCB floor plan, 75 × 65 mm, grouped by subsystem.

![Fig. 4 First placement](PCB.png)

**Fig. 4** First part placement with the unrouted connections (ratsnest).

## 9/29/2026

**Objective.** Set up net classes, trace widths and ground pours.

I set up net classes and trace widths. Power traces (VBAT, VBUS, BAT_N) are 0.8 mm, the 3.3 V rails are 0.4 mm, the motor and speaker outputs are 0.5 mm, and signals are 0.2 mm. Where a wide trace runs into a small pad, I neck it down near the pad.

Both layers have a GND pour, with the bottom layer kept as unbroken as possible. I also had to fix a git merge I'd left half-finished in our notebook repo.

## 9/30/2026

**Objective.** Route the board, clear DRC, and send the Gerbers for the first order.

I routed the board and worked DRC down from 106 errors to 0. These were the main fixes.
- Rerouted a trace that was shorting BNO_CLKSEL0 to HOST_SDA.
- Changed the ESP32's thermal vias from 0.2 mm to 0.3 mm holes, which is the fab minimum.
- Put vias in the fuel gauge's ground pad and changed the pours so SMD pads connect solid instead of through thermal reliefs.
- Allowed solder mask bridging on the fine-pitch parts (U3 and U8).
- Cleaned up dangling tracks and isolated islands in the ground pour.

I swapped the USB-C footprint to KiCad's built-in USB4085 footprint to match the ECE 445 tutorial. That also meant changing the schematic symbol to USB_C_Receptacle_USB2.0_16P, because the shield pins are numbered differently. I lined the connector up with the board edge using the footprint's PCB Edge marker.

I added four test points (VBAT, 3.3V, GND and ISNS_MOT) for our verification tests. I also added silkscreen labels for the connector names with + and - marks, BOOT and RST, the test point names, and our team info. I gave the mounting holes proper references (H1 to H4) and marked them "not in schematic", then got DRC with schematic parity down to 0 errors and 0 warnings.

Finally, I exported the Gerbers and drill files and ran them through JLC's DFM check. The first run flagged a via touching a pad and a through-hole pad too close to an SMD pad, so I fixed both. Everything else it flags is expected, like mask bridging on fine-pitch parts, silkscreen clipped at vias (cosmetic), and the 0.6 mm USB-C shield slots. The final board is 75 × 65 mm, 2 layers (Figures 5 to 8).

![Fig. 5 Routed traces](PCB%20traces.png)

**Fig. 5** Rev A routed, both layers shown.

![Fig. 6 Top layer pour](PCB%20Top%20Layer%20Filled.png)

**Fig. 6** Top layer with the GND pour filled.

![Fig. 7 Bottom layer pour](PCB%20bottom%20layer%20filled.png)

**Fig. 7** Bottom layer GND pour, kept as unbroken as possible.

![Fig. 8 3D model](PCB%203D%20model.png)

**Fig. 8** 3D view of Rev A.

I then sent the compressed gerber files to the TA for pcb ordering.

## 10/2/2026

**Objective.** Write my design document sections and recheck the power budget.

I wrote my sections of the design document, which were the power subsystem, the haptic subsystem, physical design, and the battery and current sense tolerance analysis. Writing them made me recheck a lot of numbers.

- The VL53L5CX datasheet gives 313 mW while ranging at 3.3 V, which is about 95 mA typical and up to 130 mA, not the 40 mA we assumed in the proposal. I redid the power budget with the real numbers. Typical draw is now 214.5 mA and worst case is 373 mA.
- The 20% PWM level from the proposal is only about 0.8 V at the motor, which won't start a coin ERM, and full duty on a 4.2 V cell would overdrive a 3 V motor. I changed the strength levels to target motor voltages (3.00, 2.55, 2.10 and 1.65 V) with the duty cycle from Eq. 5, plus a 30 ms kick at 3 V to get the motor spinning. The firmware does the fault check during that kick, since the duty and the signal are highest there.

    **Eq. 5** D = V_target / V_BAT
- The current reading works out to Eq. 6, because the RC filter averages the PWM. With the resistor tolerance, the INA181 offset and gain error, and the ADC error, the worst case is about ±5.4 mA.

    **Eq. 6** V_ISNS = R_sense × G × D × I_on = 0.2 Ω × 50 × D × I_on = 10 Ω × D × I_on

We also decided to switch from a Li-Po pouch to an 18650 Li-ion cell. It's the same 3.7 V nominal and 4.2 V full charge, so nothing on the board changes. With 2500 mAh the runtime is about 11.1 hours typical and 5.7 hours worst case. The downside is charging takes 6 to 7 hours at our 500 mA, since the MCP73831 is linear and thermally limits.

## 10/5/2026

**Objective.** Prepare for the design review.

I prepped for the design review. I went back over every part I picked so I could explain why it was chosen over the alternatives, like the LDO vs the buck-boost, the DW01A vs the BQ29700, and a discrete motor driver vs a DRV2605. The high-level requirements also got updated to 2.5 m detection with low, medium and high zones, audio and haptic cues within 50 ms of each other, and a 4-hour runtime, which we still clear with the 18650.

## 10/8/2026

**Objective.** Check the schematic against every datasheet before the first order.

I did a full check of the schematic against every datasheet before the first order. Everything on the power and motor sheet matched. A few things on the sensor sheet still need attention.
- The BNO086 has no clock source. CLKSEL0 defaults to the external crystal and there isn't one, so the firmware has to drive CLKSEL0 high or we need to add a 32.768 kHz crystal.
- The VL53L5CX should have 4.7 µF plus 0.1 µF on its supplies, but AVDD only has the 4.7 µF and IOVDD only has the 0.1 µF.
- The sensor pull-ups go to +3.3V instead of +3V3_SENS.

I added two LEDs. D3 is a power LED on the 3.3 V rail through 1.5k, so we can see the switch and LDO are working. D4 is a status LED on IO16 through 1k, so the firmware can blink a heartbeat. I drew both backwards the first time and had to flip them so the cathode faces GND. I also found out D2 only means charging, so it says nothing about whether the board has power.

I reran DFM on the new Gerbers and emailed them to our TA for the first order.

## 10/22/2026

**Objective.** Clean up the routing under the sensors for Rev B.

Rev B. My teammate was worried about traces running under the IMU and ToF sensor. They wouldn't really affect the readings, but it's bad practice since it breaks up the ground plane under the parts, so I moved them.
- Rerouted HOST_SCL around U9 instead of under it, and moved the ENV_SDA trace out from under the chip. That trace was also 0.5 mm because I had the width set by hand, so I set everything back to the net class widths.
- Added a custom DRC rule to catch vias in SMD pads, after finding one that slipped through on Rev A. The only one it flags now is the GND via in U11's exposed pad, which is on purpose, so I excluded it with a comment.
- Rerouted the INA181's IN+ straight to the sense resistor pad instead of tapping the motor trace, so it's a proper Kelvin connection.
- U4 and U7 had no courtyards, so I added them to the footprints.
- Moved a bunch of reference labels off vias. Silkscreen-to-hole dangers went from 25 down to 3.

DRC came back clean, DFM showed only the expected footprint and silkscreen items, and I sent Rev B to our TA.

## 10/25/2026

**Objective.** Get the battery and part orientations ready for assembly.

I got ready to assemble. I picked a battery, the US Electronics USE-18650-2600PCBJST, which has a JST-PH plug that goes right into J1. I also checked the part details before soldering.
- The yellow seal on the VL53L5CX is a liner that stays on through reflow and comes off at the end.
- On the DW01A, pin 1 is the bottom left pin with the text upright.
- On the LEDs, I used the diode test on my meter to find the cathode before placing them.

## 10/27/2026

**Objective.** Assemble the board and bring up power and USB.

We assembled the board. The SMD parts went through the reflow oven on profile 1 (180 C, ta 120, b 255) for the low-temp paste, and I hand soldered the USB-C connector. Its pins are tiny, so I used lots of flux and dragged solder across each row since I didn't have a fine tip.

Bring-up didn't work at first. VIN on the LDO had 3.7 V but the output was 0 V. EN was 0 V because we didn't have the power switch yet. I put a jumper across J4 and the 3.3 V rail came up. I wired the motor with red to MOTOR + and blue to MOTOR -.

The ESP32 showed up as COM8 but kept disconnecting. The flash was empty, so it kept resetting. I set up Arduino IDE for the ESP32-S3, put it in download mode with BOOT and RST, and flashed an I2C scanner. Uploads work, which means USB data and the ESP32 are good.

## 10/28/2026

**Objective.** Find out why neither I2C bus responds.

The I2C scan found nothing on either bus, so I spent the day debugging.
- My diagnostic sketch showed the ToF SCL line (IO8) reading 0. The line itself was at 2.7 V, so the ESP32 wasn't connected to it. My partner's code used the old breadboard pins (8/9 for the ToF and 7 for the IMU reset), so I put together a pin map from our schematic so we all use the same one.
- I checked continuity from the ESP32 module pins to their resistors. Pin 6 (INT) was open, and I learned you have to probe the module's half-hole, not the board pad, or you only test the trace. I resoldered every pin on the module.
- After that the 3.3 V LED started flashing and USB kept dropping. The bench supply was set to 3.3 V on J1. That's too low for the LDO to regulate, and when it sagged to 2.4 V it hit the DW01A's overdischarge cutoff. Setting it to 3.7 V fixed it.
- IO8 now reads 1, so the resolder fixed the ESP32 side. The ToF bus now gives a clean NACK. Power, LPn and I2C_RST at the sensor are all correct, so the problem is U8 itself, either its orientation or a bad joint under it. Next is to check orientation and reflow it with hot air.
- The host bus (IMU and fuel gauge) still times out even with the BNO held in reset, so that's still open. D2 has also never lit, which I still need to track down.

## 10/29/2026

**Objective.** Add test headers and finish Rev C.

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

## 11/13/2026

**Objective.** Get the charger working and write my Individual Progress Report.

The charger fix below was done in the days before the IPR (the IPR, dated 11/13, reports it as done). I didn't record the exact day.

With USB plugged in, the charge LED (D2) stayed off and the battery voltage didn't rise. On the MCP73831 (U7), the PROG pin (pin 5) read 3 V. During a normal charge it should sit near 1 V, so the program resistor wasn't doing its job. When I touched the meter probe to PROG the LED lit up, because the meter gave it a path to ground. That pointed at R13.

R13 measured open. I replaced it with a 2.00 kΩ part (EIA-96 code 30B, which is 200 × 10 Ω). The LED now turns on and the battery voltage climbs. That brings the charge current back to 500 mA (Eq. 1).

U7 gets warm while charging. That's expected for a linear charger, since it burns the difference between VBUS and the battery as heat (Eq. 7) [3].

**Eq. 7** P_U7 ≈ (V_BUS − V_BAT) × I_REG = (5.0 − 3.7) V × 0.5 A ≈ 0.65 W

I also wrote the IPR covering my power and haptic subsystems, the PCB revisions and bring-up so far. I redrew the block diagram with only horizontal and vertical lines. The report was late, so I emailed our TA (Eric) to explain and to say it reflects the board's current state.

## 11/15/2026

**Objective.** Build a backup board (Version D) with the ToF sensor on a breakout, since the bare VL53L5CX was so hard to solder.

I replaced U8 and its passives with a 9-pin header (J10) for the ST VL53L5CX-SATEL breakout. The pinout comes from ST data brief DB4506 [23].

| J10 pin | Signal | Connected to |
|---|---|---|
| 1 | GND | GND |
| 2 | IOVDD | +3V3_SENS |
| 3 | AVDD (breakout regulator input, 3.3 to 5 V) | +3.3V |
| 4 | PWR_EN (regulator enable, internal pull-down) | +3V3_SENS |
| 5 | LPn | IO4 |
| 6 | SCL | IO8 |
| 7 | SDA | IO7 |
| 8 | I2C_RST | IO5 |
| 9 | INT | IO6 |

I first planned AVDD on VBAT, but VBAT was too far to route, so it goes to +3.3V. That's inside the breakout's 3.3 to 5 V input range. PWR_EN has to be tied high, because its internal pull-down would keep the breakout's regulator off and the sensor would never range.

On the schematic I had R16 wired to pin 8 instead of SDA, so I switched to net labels to make the connections clear. After the update from schematic, U8 was still on the PCB until I ticked "Delete footprints with no symbols". DRC and DFM were clean. I ordered this one from JLC myself with a framed stencil.

## 11/?/2026, between 11/15 and 11/28 (DATE TO CONFIRM)

**Objective.** Find out why the motor wouldn't run.

With the PWM on IO2, the motor didn't spin, the area around the current-sense amp (U4) and R7 got hot, and the supply current jumped. At the time of the IPR I thought U4 itself was damaged. I first checked that Q1's gate is pin 1 and that the PWM reached it. Then I found the flyback diode D1 (SS14FL) was soldered backwards.

Backwards, the diode connects VBAT to the drain node. When Q1 turns on, that node goes to ground, so the diode conducts straight from VBAT through Q1 and R7. That's a short, which is why that area heated up. I flipped D1 so the stripe (cathode) faces VBAT. The motor now runs, and U4 survived, so it didn't need replacing.

## 11/28/2026

**Objective.** Move the breadboard firmware (v4) onto the PCB's pin map.

I remapped every pin to match our schematic.

| Function | GPIO |
|---|---|
| ToF SDA / SCL | IO7 / IO8 |
| ToF LPn / I2C_RST / INT | IO4 / IO5 / IO6 |
| IMU + fuel gauge SDA / SCL | IO10 / IO11 |
| IMU INT / CLKSEL0 / RST / BOOTN | IO9 / IO12 / IO13 / IO14 |
| Motor PWM / current sense | IO2 / IO1 |
| I2S DIN / BCLK / LRCLK | IO17 / IO18 / IO21 |
| Status LED (D4) | IO16 |

Our board has no 32.768 kHz crystal, so the firmware drives CLKSEL0 high before releasing the IMU's reset. The PCB ties SA0 to ground, so the IMU is at 0x4A (the SparkFun breakout we used on the breadboard is 0x4B, so the code tries both). I also capped the motor duty at 182 of 255 so the 3 V motor never sees more than 3.0 V on a full 4.2 V cell (3.0 / 4.2 = 71%).

## 11/29/2026

**Objective.** Draft my slides for the final presentation.

I drew a power tree for the Power slide (Fig. 9). Solid lines are power and dashed lines are signals.

![Fig. 9 Power tree](power_tree.png)

**Fig. 9** Power path from USB-C to the 3.3 V rails, the motor and the speaker amp.

## 12/1/2026

**Objective.** Solder the ToF sensor directly onto the PCB and start on the IMU.

We soldered the VL53L5CX directly onto the board instead of using the breakout, and it ranges correctly. Using breakouts would cost us points, so both sensors need to work on the PCB. The BNO086 (U9) was still not detected, so I started debugging it.

## 12/2/2026

**Objective.** Narrow down why the on-board IMU isn't detected.

I measured everything I could reach from outside the chip.

| Measurement | Reading | Meaning |
|---|---|---|
| Resistance across C20 (+3V3_SENS decoupling), power off | ~250 Ω | Same as the 3.3 V rail, so normal |
| Resistance across C19 (BNO pin 9, CAP), power off | Open | No bridge from CAP to ground |
| C19 pad 2, powered, firmware running | 1.7 V | Chip's internal regulator is running, so its power joints are good |
| ESP32 pin 17 (INT), powered | 2.8 V, never goes low | Chip isn't signalling that it booted |
| CLKSEL0 / BOOTN at the ESP32 | 3.3 V / 3.3 V | Straps driven correctly from the ESP32 side |
| RST (IO13) | 3.3 V, flickers during begin() retries | Normal |

An earlier 25 mV reading on pin 9 and a 2.2 V reading on RST were taken with no firmware driving the pins, so I threw those out.

I wrote a debug sketch (PATH_imu_debug.ino) that pulses reset, watches INT for 1 s, scans the IMU bus at 100 kHz, then tries begin() at 0x4A, 0x4B, and 0x4A with no INT pin. The result was "INT never went low", with only 0x36 (the fuel gauge) found. The bus works, so the BNO isn't booting.

From the BNO08X datasheet [19], the chip samples its straps at reset. CLKSEL0 = 1 with CLKSEL1 low or floating selects the internal oscillator. PS0 = PS1 = 0 selects I2C. BOOTN low enters the bootloader. Everything I could reach was correct, and PS0 and PS1 can only be probed under the chip. So the problem is joints under the package.

## 12/3/2026

**Objective.** Rework the IMU and set up a fallback for tilt if it can't be fixed.

I removed U9 with hot air. Pad 21 lifted off the board, but it's a reserved no-connect pin, so nothing is lost. I learned that pressing down on an LGA while it reflows squeezes solder out into bridges, and that uneven solder is the usual reason some pads never touch. For the next attempt I tinned the chip's pads, leveled them with wick so every pad looked the same, fluxed the board pads, and reflowed at 330 to 350 °C on low airflow without pressing.

After one attempt, INT went low after 3 ms, but the scan showed 0x40, 0x57 and 0x7D, and the fuel gauge at 0x36 had disappeared. Those were fake addresses from a disturbed bus. Either a bridge on SDA or SCL, or PS0/PS1 not connecting so the chip booted in UART or SPI mode and drove pin 20 itself.

As a backup I wrote firmware v5, which estimates tilt from the ToF if the IMU isn't found. It treats the bottom row of the grid as the floor and compares the floor distance to a level-pose baseline. After another reflow, the IMU came up on the PCB and v5 wasn't needed.

Next I reviewed our firmware against every requirement and wrote firmware v6. The main design changes are below. The full reasoning is in the 12/4 entry.

- The ToF runs 8×8 at 15 Hz. The zone (low, mid or high) comes from each zone's computed height (Eq. 8), not from which row it falls in, so tilt is handled continuously.
- Anything computed below 0.12 m is floor and ignored. LOW is under 0.55 m, MID is under 1.45 m, and HIGH is above that.
- Only obstacles within 2.0 m horizontal distance (Eq. 9) alert.
- Audio moved to its own FreeRTOS task with sine waves, so beeps no longer freeze the sensor loop. The old 440/880/1760 Hz tones were exact octaves and sounded alike, so the zones now use 500, 1200 and 2800 Hz. Volume was cut to about half.
- The motor voltage ramps with distance (Eq. 10) and is converted to a duty cycle using the measured battery voltage (Eq. 5), so strength stays the same as the battery drains.
- Motor current is read from the current-sense amp (Eq. 11) to flag a disconnected motor.
- Fast approach uses a least-squares slope over the last 5 frames, alerting above 2000 mm/s inside 3.0 m.
- Drop detection uses the IMU's stability classifier plus a rotation of more than 35° from the level pose.
- Triple tap only counts after the cane has been still for 1 s.
- Battery voltage and charge are saved to flash every 5 minutes for the runtime test.
- The Serial Monitor prints events ([ALERT], [CLEAR], [FAST], [DROP], [MODE], [TIMING]) and a 2 s status line instead of every frame.

**Eq. 8** h = h₀ + d · sin(θ_row + θ_tilt), with θ_row = (3.5 − r) × 5.625° and h₀ = 0.9 m

**Eq. 9** d_h = d · cos(θ_row + θ_tilt) · cos(θ_col), with θ_col = (c − 3.5) × 5.625°

**Eq. 10** V_motor = 1.65 V + (2000 − d_h) / (2000 − 300) × (3.00 − 1.65) V, for 300 mm < d_h < 2000 mm

**Eq. 11** I_avg = V_ISNS / (0.2 Ω × 50) = V_ISNS / 10 Ω, and I_on = I_avg / D

The 45° field of view is from the VL53L5CX datasheet [11]. Here d is the ToF distance, r and c are the row and column (0 to 7), and θ_tilt is the IMU tilt from the level pose. The 5.625° comes from the 45° field of view split into 8 zones.

## 12/4/2026

**Objective.** Bring up firmware v6, measure end-to-end latency, and update our requirements and verification.

**Bring-up.** The first compile failed with "'Obstacle' does not name a type". The Arduino IDE generates function prototypes above where the struct was defined, so I moved the struct definitions to the top of the sketch.

The motor only started at about 1 m, which is too late to react while walking. I raised the haptic start from 1000 to 2000 mm, and set the confirm window from 2000 ms to 0. At walking speed (1.3 m/s), 2 s of waiting costs about 2.6 m of warning distance. It still felt late. The `g` grid showed "62H" for an object 62 cm away, meaning it computed that object's height above 1.45 m. HIGH objects never vibrate continuously, so the tilt or level pose was wrong. Recapturing the level pose with `n` and checking the tilt with `t` is the fix.

**Latency test.** The firmware timer ([TIMING] line) read 0.67 ms from getRangingData() returning to i2s_write(). That's believable, but it starts after the ToF data has already been read over I2C. To measure the whole chain I used an oscilloscope.

| Setting | Value |
|---|---|
| Scope | Keysight MSO-X 3024T |
| CH1 | ToF INT at ESP32 module pin 6 (IO6), 1 V/div |
| CH2 | Motor PWM at the Q1 gate, 1 V/div |
| Ground | Both probe clips on PCB GND |
| Timebase | 20 ms/div, trigger point near the right edge |
| Trigger | Pulse width on CH2, negative pulse > 10 ms, 1.5 V, Normal mode, Single |

On the bench, walls and the bench itself kept the motor on at 2 m range, so for this test I temporarily set DETECT_MAX_MM and HAPTIC_START_MM to 300. Then I brought a hand to about 15 cm in front of the sensor. The pulse-width trigger only fires when the gate has been off for over 10 ms, so it catches the motor turning on and ignores the 20 kHz PWM gaps.

Problems I hit along the way:
- The trigger was first left on CH1 at 0 V, so it fired instantly on noise.
- The pulse-width qualifier was set to "<" instead of ">".
- Both channels showed about ±1 V of 60 Hz hum, from ground clips not making good contact.
- The CH1 probe slipped off INT once, so the trace went flat.

![Fig. 10 Latency capture](scope_latency.jpg)

**Fig. 10** Yellow is ToF INT, green is the motor gate. The sharp yellow drops are frame-ready signals, 65.8 ms apart (15.2 Hz). The motor turns on at 0 ms.

The last INT drop before the motor turns on is at about −40 ms, so the time from frame ready to motor signal is about 40 ms. That's under our 100 ms requirement. It also matches the firmware number. About 35 ms reading the 8×8 frame over I2C, plus under 1 ms of processing. The earlier drop at about −107 ms is the previous frame, before the hand was in view. If it had seen the hand, the motor would have started around −70 ms.

The worst case from an object appearing adds one frame of waiting (Eq. 12).

**Eq. 12** t_worst ≈ T_frame + t_read+decide ≈ 68 ms + 40 ms ≈ 108 ms to the motor signal

Add about 17 ms for the audio buffer and fade-in, and 20 to 40 ms for the motor to spin up. I still need 4 more scope captures for the 5 trials. DETECT_MAX_MM and HAPTIC_START_MM must go back to 2000 afterwards.

**Runtime.** A 4-hour run doesn't fit in the demo, and the USB cable charges the battery, so I can't log over serial during a long test. The firmware now saves voltage and charge to flash at power-on and every 5 minutes, and the `r` command adds an end sample and projects the runtime (Eq. 13). The pass line for 4 hours is no more than 25% used per hour, which is 6.25% over a 15-minute demo.

**Eq. 13** t_projected = 100% / (charge used / elapsed time)

**Requirements and verification.** I updated our R&V table to match the final firmware and what we can actually test. The full table, with requirement text, verification steps and the reason for each change, is in our final R&V document.

| # | What changed | Why |
|---|---|---|
| 1 | Range limit 2.5 → 2.0 m, zone from computed height | The 2.3 m check would fail. Row-based zones were only right near 2 m |
| 2 | Alert before 1.5 m instead of at 2–2.5 m. Added 3 haptic pulses. Pass bar 4 of 5 | Two walkers close 0.5 m in 0.2 s, too narrow a window. ToF range varies with clothing |
| 3 | 400 Hz beeps for 5 s, starting within 3 s. Drop onto a mat only | Old code warbled forever. A caught cane keeps moving and may not register |
| 4 | Indoor mode ignores outer 2 of 8 columns. Box raised to sensor height | ToF is now 8×8. A box on the floor at 0.7 m is below the sensor's view |
| 5 | Taps only count after 1 s still. Added a walking test | A white cane taps the ground constantly |
| 6 | Replaced the 2 s persistence requirement with floor rejection at −15° tilt | Confirm window is now 0 s. The floor is the main false-alert risk |
| 7 | Haptic ramp from 2.0 m to 0.3 m, measured with the % readout | Starting at 1 m left too little reaction time |
| 8 | Removed "not including the 2 second window" | Window is now 0 s |
| 9 | Haptic starts at 2.0 m instead of 1 m | Matches #7 |
| 10 | One pulse for head-height objects at any distance | Original only covered 1–2 m |
| 11 | "Close-range pulse" reworded to vibration | Mid zone vibrates continuously |
| 12 | One 150–250 ms beep per zone at 500 / 1200 / 2800 Hz, every 1.75 s | Old beeps were too short, only on change, and octaves sounded alike |
| 13 | Current within ±10 mA of a meter, unplugged motor flagged within 1 s | Holding the gate low proves nothing. A coin ERM can't be stalled by hand |
| 14 | No change. Gap now printed every alert | |
| 15 | Added level capture and tilt check before the trials | Height-based zones need a correct level pose |

**Final verification results** (fill in as each test is run)

| # | Requirement | Measured result | Pass |
|---|---|---|---|
| HL1 | Detect up to 2 m | | |
| HL2 | Feedback within 100 ms | ~40 ms on scope (1 of 5 trials), 0.67 ms firmware | |
| HL3 | 4 h on one charge | | |
| 1 | Zones at 2.0 m, none at 2.3 m | | |
| 2 | Fast approach before 1.5 m | | |
| 3 | Drop beeps for 5 s | | |
| 4 | Indoor ignores side columns | | |
| 5 | Triple tap switches mode | | |
| 6 | Floor ignored at −15° | | |
| 7 | Haptic ramps 2.0 → 0.3 m | | |
| 8 | Latency ≤ 100 ms | | |
| 9 | Haptic starts at 2.0 m | | |
| 10 | Single pulse for head height | | |
| 11 | Closer object wins | | |
| 12 | Beep repeat and cooldown bypass | | |
| 13 | Current within ±10 mA, disconnect flagged | | |
| 14 | PWM-I2S gap ≤ 50 ms | | |
| 15 | ≥ 90% zone accuracy at ±15° | | |

## 12/6/2026

**Objective.** Revise my presentation slides after the mock presentation feedback.

The feedback was that the slides had far too much text, needed more visuals and diagram titles, needed Problem and Solution slides up front, and needed a clear visual of which requirements we met. For my slides:
- **Power.** Replaced the text with the power tree (Fig. 9) and three key numbers.
- **Power results.** Replaced the table with result tiles, each showing the measured value and a check (Fig. 11).
- **Hardware challenge.** Cut it down to the ToF and IMU soldering problem, shown as two problem/cause/fix cards and a debug flow (Fig. 12).
- **Motor & Audio.** Cut it to two lines: distance sets vibration strength, height sets pitch.

![Fig. 11 Power results](power_results.png)

**Fig. 11** Power verification results.

![Fig. 12 Hardware challenge](hw_challenge.png)

**Fig. 12** ToF and IMU soldering challenge and how we debugged it.

## References

[1] USB Implementers Forum, "Universal Serial Bus Type-C cable and connector specification," release 2.3, Oct. 2023.

[2] STMicroelectronics, "USBLC6-2 very low capacitance ESD protection," datasheet. https://www.st.com/resource/en/datasheet/usblc6-2.pdf

[3] Microchip Technology, "MCP73831/2 miniature single-cell, fully integrated Li-ion, Li-polymer charge management controllers," datasheet DS20001984H, 2020. https://ww1.microchip.com/downloads/en/DeviceDoc/MCP73831-Family-Data-Sheet-DS20001984H.pdf

[4] US Electronics Inc., "Battery specification USE-18650-2600PCBJST." https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/5335/USE-18650-2600PCBJST.pdf

[5] Fortune Semiconductor, "DW01A one cell lithium-ion/polymer battery protection IC," datasheet rev. 1.2, Sep. 2011. http://www.ic-fortune.com/upload/Download/DW01A-DS-12_EN.pdf

[6] Fortune Semiconductor, "FS8205A dual N-channel enhancement mode power MOSFET," datasheet rev. 1.7, Aug. 2016. https://www.ic-fortune.com/upload/Download/FS8205A-DS-17_EN.pdf

[7] Analog Devices, "MAX17048/MAX17049 3 µA 1-cell/2-cell fuel gauge with ModelGauge," datasheet rev. 7, Nov. 2016. https://www.analog.com/media/en/technical-documentation/data-sheets/max17048-max17049.pdf

[8] Texas Instruments, "TPS6302x high efficiency single inductor buck-boost converter with 4-A switches," datasheet. https://www.ti.com/lit/ds/symlink/tps63020.pdf

[9] Diodes Incorporated, "AP2112 600 mA CMOS LDO regulator with enable," datasheet DS39724 rev. 2-2, Jun. 2017. https://www.diodes.com/assets/Datasheets/AP2112.pdf

[10] Espressif Systems, "ESP32-S3-WROOM-1 / WROOM-1U datasheet." https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf

[11] STMicroelectronics, "VL53L5CX time-of-flight 8x8 multizone ranging sensor with wide field of view," datasheet. https://www.st.com/resource/en/datasheet/vl53l5cx.pdf

[12] Alpha and Omega Semiconductor, "AO3400A 30 V N-channel MOSFET," datasheet. https://www.aosmd.com/res/datasheets/AO3400A.pdf

[13] onsemi, "SS14FL surface mount Schottky barrier rectifier," datasheet. https://www.onsemi.com/pdf/datasheet/ss14fl-d.pdf

[14] Espressif Systems, "ESP32-S3 technical reference manual," LED PWM controller and SAR ADC chapters. https://www.espressif.com/sites/default/files/documentation/esp32-s3_technical_reference_manual_en.pdf

[15] Texas Instruments, "INAx181 bidirectional, low- and high-side voltage output, current-sense amplifiers," datasheet. https://www.ti.com/lit/ds/symlink/ina181.pdf

[16] IPC, "Generic standard on printed board design," IPC-2221B, Nov. 2012.

[17] JLCPCB, "PCB manufacturing and assembly capabilities." https://jlcpcb.com/capabilities/pcb-capabilities

[18] Espressif Systems, "Arduino core for the ESP32," version 3.3. https://github.com/espressif/arduino-esp32

[19] CEVA Inc., "BNO08X data sheet," rev. 1.17.

[20] Analog Devices, "MAX98357A tiny, low-cost, PCM class D amplifier with class AB performance," datasheet. https://www.analog.com/media/en/technical-documentation/data-sheets/max98357a-max98357b.pdf

[21] ECE 445 Course Staff, "Safe practice for lead acid and lithium batteries," University of Illinois Urbana-Champaign, 2016. https://courses.grainger.illinois.edu/ece445/documents/GeneralBatterySafety.pdf

[22] ECE 445 Course Staff, "Final demo guidelines," University of Illinois Urbana-Champaign. https://courses.grainger.illinois.edu/ece445/guidelines/final-demo.asp

[23] STMicroelectronics, "VL53L5CX-SATEL breakout board," data brief DB4506, 2021.
