# VideoStab — Gyro-Only (WitMotion WT901C TTL)
Real-time **hardware-aided** electronic stabilization that uses a WitMotion
**WT901C TTL** IMU. We integrate gyro rates, map them to camera axes using
configurable mount angles, and cancel motion by warping with a combined rotation
+ translation. Encoded with `mpph264enc`, streamed over UDP.

## Hardware
- IMU: **WitMotion WT901C TTL**
- Serial: default `/dev/ttyS3` (change in `WT901CTTL imu("/dev/ttyS3");`)
- Typical full-scale: 2000
- Default baudRate : 115200 (change in WitMotion app)
