# Septmeber 30th, 2026
**Author** Juheon Woo

## Objective
Come up with a better way to alert the user of approaching obstacle.

## What was done
- Use a "clock" system to notify the user of approaching obstacle. Since the cane and the device is only front facing, it will cover 9 ~ 3 angles of an analog clock (180 degrees)
- If an obstacle is at the center of the user's movement, then the audio will alert the user by saying something like "12".
- One coin motor's PWM cycle will be controller to notify the user of the distance to the obstacle. Intense -> closer. The motor's vibration and the audio will have to be synced perfectly.

![new_notification](notification_system.png)
