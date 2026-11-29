# ESP32 firmware

Add-on sensors on the ESP32, connected to the Raspberry Pi over USB.

| Sensor | Topic | Rate | Notes |
| --- | --- | --- | --- |
| VL53L0X time-of-flight | `/front_distance` (metres) | ~10 Hz | Range is limited by the sensor, not by code |
| 128x64 OLED | (display only) | | Shows distance, IDLE/DRIVING, NO LINK after 3 s without updates |
| MPU-9250 IMU (planned) | `/imu/data` (`sensor_msgs/Imu`, frame `imu_link`, ENU) | 50 Hz or more | Needed for the EKF "fused" condition |

Put the firmware project (Arduino or PlatformIO) in a subfolder here, for example `esp32/front_sensor/`.
