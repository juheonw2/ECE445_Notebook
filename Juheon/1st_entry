# Septmeber 18th, 2026
**Author** Juheon Woo

## Objective
Come up with detailed goals regarding the project, including parts being used, specific success criteria, and methods to be implemented in the project.

## Work that was done
- Created generalized block diagrams that explain the overall flow of the device made in the project. The block diagram explains the workflow between the power & motor subsystem, processor subsystem, and the IMU and sensor 
subsystem. Below were the images created for the proposal.

![Block Diagram](blockdiagram.png)

![General Function](project_diagram.png)

- In addition, I made minor part changes for the IMU. Originally I was going to use the LSM6DSTR-C, however, this IMU only provides raw accelerometer and gyroscope data, which will add a lot of mathematical
complexity and burden for the processor. This would become a problem in terms of the software. To resolve this issue, I decided to switch to BNO085, which has a built-in coprocessor that handles and filers
sensor noise and fusion without additional software implementation. This would provide the processor better data and make it quicker to process and less error-prone. In the end, I switched out to BNO086 because
BNO085 is being phased out and therefore is not that widely available on its own on sites like digikey, so I switched to BNO086 which pretty much as same capability but much more widely available.


