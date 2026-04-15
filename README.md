# IMUheading
Project to compute heading using Pololu imu v9. Sensors on IMU chip LSM6DS33 3-axis gyroscope and 3-axis accelerometer LIS3MDL 3-axis magnetometer atan2(y, x) will provide angle relative to magnetic north

Need to compute tilt‑compensated magnetic compass heading
Default forward direction is +X
Ref:
https://github.com/pololu/lis3mdl-arduino/blob/master/examples/HeadingWithLSM6/HeadingWithLSM6.ino

Process
1 - calculate magnetic north (LIS3MDL)
2 - determine normal gravity vector (LSM6DS33)
3 - Cross product of Mag N x Normal g give East
4 - Cross product of Normal g x East gives North
5 -  Project +x vector onto North East horizontal plane and compute anlge
