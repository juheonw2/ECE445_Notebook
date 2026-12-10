PATH — Lab Notebook (Kori Gillis-Harry)

Project: PATH — Proximity Awareness Through Haptics (Project 26)
Team: Kori Gillis-Harry, Zeead Sowelam, Juheon Woo — TA: Eric Tang
My focus: firmware and the sensing/classification algorithm (tilt compensation, zone classification, feedback logic), plus testing and documentation.

PATH is a cane attachment for the visually impaired. A VL53L5CX time-of-flight (ToF) sensor and a BNO086 IMU feed an ESP32-S3, which classifies obstacles into low, mid and high zones and drives an audio tone (MAX98357A) and an ERM coin motor for haptic feedback. One entry per week below covers what I developed that week.

Week of 21 Sep 2026

Objectives: Lock down what the device has to do and get the paperwork started so the rest of the semester has a target.

What was done:

Wrote the team contract with Zeead and Juheon and split the work: Zeead on the power/PCB hardware, Juheon on the sensor drivers and board bring-up, me on the sensing/classification firmware and testing.
Set the high-level requirements: detect obstacles out to 2.0 m, classify them into low/mid/high zones with ≥90% accuracy, hold that classification as the cane pitches ±15°, and scale the haptic strength with distance.
Drafted my sections of the design document (problem, solution, high-level requirements).

Main idea carried over from the proposal: a white cane only tells you about the ground right in front of you, so PATH adds height awareness (knees vs. torso vs. head height) without replacing the cane.

Week of 28 Sep 2026

Objectives: Choose the sensing/feedback parts and get them on the order form.

What was done:

Built the BOM and the parts order form.
Picked the main parts off their datasheets: VL53L5CX ToF (multizone, up to 8×8 @ 15 Hz or 4×4 @ 60 Hz), BNO086 IMU (gives a fused rotation vector so I get tilt directly), MAX98357A I2S amplifier for the tones, and an ERM coin motor driven through an AO3400A MOSFET for the haptics.
Confirmed the ToF and IMU both run on I2C so they can share a bus with the ESP32-S3.

Reasoning noted for later: the VL53L5CX's multizone output is what makes height zones possible at all — a single-point ToF couldn't tell a low obstacle from a high one.

Week of 5 Oct 2026

Objectives: Design review, and start writing firmware on the breadboard.

What was done:

Went through the design review with the instructor and TAs.
Started the breadboard firmware: got the ESP32-S3 reading VL53L5CX multizone frames over I2C and printing the per-zone distances to the serial monitor so I could see the grid live.
Confirmed each zone maps to a known angle: in 4×4 mode the 45° vertical field of view splits into four rows of 11.25° each.

First difficulty: the frame-ready timing. The sensor raises an interrupt when a frame is ready, so I keyed the read off that instead of polling blindly.

Week of 12 Oct 2026

Objectives: Breadboard demo — show the sensor actually driving feedback.

What was done:

Breadboard demo passed.
Extended the firmware so a sensor zone maps to an output: a detected obstacle plays an audio tone and buzzes the motor. At this stage the zone→feedback mapping was still simple (nearest zone only), no tilt handling yet.
Verified the audio path end to end: ESP32-S3 → I2S → MAX98357A → speaker, and the motor path through the MOSFET gate.
Week of 19 Oct 2026

Objectives: Make the height classification real — fold in cane tilt so the zone is correct even when the cane isn't level.

What was done:

Read the BNO086 rotation vector and pulled the pitch out as the cane tilt angle θtilt, captured against a level pose at startup and clamped to ±15°.
Derived the tilt-compensated elevation angle for each zone row r (r = 0…3), and from it the obstacle height and horizontal distance. These are the core equations of the project:
θelev = (1.5 − r) × 11.25° + θtilt            (Eq. 1)
h     = h0 + d · sin(θelev),  h0 = 0.9 m       (Eq. 2)
dh    = d · cos(θelev) · cos(θc)               (Eq. 3)

where d is the measured slant distance, θc is the column angle, and h0 is the sensor's height in normal use. Eq. 1 recenters the four rows about the sensor axis (±16.875° and ±5.625°) and adds the live tilt; Eq. 2 is just the vertical component of the ray; Eq. 3 projects the same ray onto the ground.

Classified each zone by θelev: LOW below −12°, MID between −12° and +12°, HIGH above +12°. Because the ±12° thresholds sit right by the row edges (±11.25°), at a level pose row 0 reads HIGH, rows 1–2 read MID and row 3 reads LOW, and the tilt term just shifts the whole set.

This is the key design decision of my part: classify by elevation angle, not raw row index, so tilt is handled in one place.

Week of 26 Oct 2026

Objectives: Stop single noisy zones from dominating; prep for the progress demo.

What was done:

Added clustering: zones within 0.25 m of the nearest obstacle are grouped as one object, and I take the median height of the cluster instead of trusting one zone.
First zone-accuracy tests on the breadboard — mostly good, but the classification flickered when an obstacle sat near a band boundary.
Prepped the progress demo.

Difficulty noted: boundary flicker. An obstacle right at a LOW/MID or MID/HIGH edge would rapidly switch zones frame to frame. Fix planned for next week.

Week of 2 Nov 2026

Objectives: Progress demo; write up individual progress; tune thresholds.

What was done:

Progress demo.
Wrote my individual progress report.
Tuned the classification thresholds and the h0 height so the mid band lines up with torso-height obstacles at a normal holding height.
Week of 9 Nov 2026

Objectives: Kill the boundary flicker and verify tilt compensation holds across ±15°.

What was done:

Added zone-switch debouncing: a zone change only takes effect after it persists for 5 frames and at least 400 ms. Combined with the median from clustering, this stopped the flicker without adding noticeable lag.
Ran tilt-compensation tests: with a mid-height obstacle, I pitched the cane down to −15° and up to +15° and checked the classification stayed MID. It held, which confirmed Eq. 1 is doing its job.

Analysis: the dominant error in the zone decision is the IMU tilt accuracy (~±2°), since the ±15° physical tilt is cancelled by θtilt and the row edges line up with the ±12° thresholds. The within-row ±5.625° spread only matters right at a boundary.

Week of 16 Nov 2026

Objectives: Add the extra modes and alerts beyond the core detection.

What was done:

Added indoor/outdoor mode: indoor ignores the leftmost and rightmost columns (so doorways/walls don't spam feedback); outdoor uses all columns.
Added the fast-approach alert: if something closes faster than ~2 m/s within range, the device plays a distinct 3500 Hz triple-beep with three haptic pulses.
Mock demo with the team TA.
Week of 23 Nov 2026

Objectives: Produce the demo video and the presentation.

What was done:

Recorded and edited the demo video (low/high obstacle clips, tilt-compensation clip, speed adjustments, clean beep per clip).
Built the presentation slides for my sections (problem/solution, tilt-compensation diagram, firmware control-loop flow, latency, sensor photos).
Week of 30 Nov 2026

Objectives: Mock presentation, final demo, and get the verification numbers.

What was done:

Mock presentation and final demo.
Collected the verification data for my requirements:
Zone classification: low 8/10, mid 10/10, high 9/10 → 27/30 (90%), meets the requirement.
Tilt compensation (±15°): mid held in 19/20 (95%) trials.
Confirmed feedback onset at the 2.0 m mark and haptic strength rising as the obstacle approaches.
Noted the response-time story improves at 4×4/60 Hz: the measured frame-to-feedback time is 63.2 ms, and with a 16.7 ms frame period the worst case from an obstacle first appearing to feedback is:
t_worst = T_frame + t_read = 16.7 ms + 63.2 ms ≈ 80 ms   (Eq. 4)

which is under the 100 ms requirement.

Week of 7 Dec 2026

Objectives: Finish the final presentation and the written report.

What was done:

Final presentation.
Wrote my report sections: the tilt-compensation math (Eqs. 1–3 above), the tolerance analysis (showing the ±2° IMU error is the dominant term and the ±15° tilt is compensated to within it), and the conclusion sections (accomplishments, uncertainties, future work).
Design verification summary for my part: detection to 2 m, zone classification at 90%, tilt compensation at 95%, feedback scaling confirmed, response time under 100 ms.

Future work I flagged: more testing with visually impaired users, raising the I2C clock or trimming the loop to cut response time further, and an 8×8 mode option to trade frame rate for finer height resolution.
