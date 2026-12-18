# Software support

[Contents](README.md) · [ROS 2 interfaces](ros2.md)

This inventory covers branch `slam` at revision `8c28ec0`. Driver availability describes the implementation in the repository. Verify operation on the physical assembly separately.

## Onboard hardware

| Module | Status | Implementation and limits |
|---|---|---|
| Raspberry Pi 5 | Implemented | The Python client manages the session, network link, and command watchdog. The ROS graph runs on the server. [Session](../../src/client/leo_client/session.py) · [Network](../../src/client/leo_client/link.py) · [Watchdog](../../src/client/leo_client/watchdog.py) |
| YDLIDAR and USB adapter | Implemented | SDK capture and angular resampling. Verify scanner variant, SDK mode, port, zero, and angle direction. [Driver](../../src/client/leo_client/hardware/lidar.py) · [Scan grid](../../src/client/leo_client/hardware/scan_grid.py) |
| Head camera | Partial | Picamera2 capture and JPEG encoding. The old profile specifies imx290 and CAD shows OV5640. Verify the installed sensor and Picamera2 environment. CameraInfo publication and lens calibration remain outstanding. [Camera code](../../src/client/leo_client/hardware/camera.py) |
| PCA9685 | Implemented | ServoKit configures a shared board frequency and pulse-width ranges. Device status reflects successful writes. [Servo driver](../../src/client/leo_client/hardware/servos.py) |
| QuicRun 1060 → 550 | Open loop | Speed is converted to throttle and sent as PWM. RPM, current, and ESC neutral are unverified by telemetry. [Calibration](../../src/client/leo_client/calibration.py) |
| DS3225MG and MG995 B | Open loop | Two position-command channels with limits and parking. Reported angles derive from the last commands. Position feedback and full head offsets in TF remain outstanding |
| Five-wire steering, ADS1115, TB6612 | Missing for this assembly | `wheel_channel` drives a ServoKit continuous_servo PWM output. ADC acquisition, H-bridge control, closed-loop position, and position-error protection still need implementation. The custom pin 15/16 assignment is a separate configuration |
| Yahboom YB-MRA02 | Partial | The protocol supports gyro_z and the bridge can publish /imu. The client sends None. USB acquisition, axis conversion, and bias calibration remain outstanding. [Protocol](../../src/shared/leo_protocol/protocol.py) |
| Optical encoder on center shaft | Missing | Edge counting, telemetry, direction, and gearing calibration remain outstanding. The placeholder odometry input expects separate left and right wheel angles. The robot has one shaft disk |
| EDUP | OS-managed | The client uses IP connectivity provided by the OS. USB Wi-Fi driver and network configuration are system responsibilities |
| Geekworm, fan, Xiaomi, HJ, switch, panel USB-C | Power and switching | The application has no telemetry for PD, fan speed, battery voltage, or switch state |
| Chassis, drivetrain, mounts, suspension | Mechanical | The code uses planar motion. A complete URDF with these joints remains outstanding |

The CAD library also contains a 0.91″ OLED, an Arduino rotary encoder, a YL-63 IR sensor, a 2831 speaker, and spare MG995/MG996R and DS-R003B servos. Their placement in the operating harness and dedicated drivers are unverified on this branch. The head uses round DS-R003B horns. The library rotary encoder and the optical shaft disk are separate devices.

## Server

| Subsystem | Implemented | Remaining work |
|---|---|---|
| Odometry | Kinematic prediction, scan matching, and filtering | measure_imu, measure_encoder, and measure_visual return None. Their flags alone cannot produce measurements. [Tracker](../../src/server/leo_server/nodes/odometry/tracker.py) · [Sources](../../src/server/leo_server/nodes/odometry/sources.py) |
| Mapping | Starts and stops slam_toolbox in teleop_slam | Verify TF and scale on a measured route. Goal navigation remains outstanding. [Process management](../../src/server/leo_server/nodes/mode_manager/slam_process.py) |
| Vision | Image processing, pose detection, tracking, and optional face embeddings | External model files are required. Visual odometry is a separate missing feature. [Pipeline](../../src/server/leo_server/nodes/vision/pipeline.py) |
| Modes | pause, teleoperation, teleop_slam, staring, silly_following | autonomy_profile_1 stores a target and outputs zero drive. The mode node initializes yaw_rate to zero and currently has no gyro input. [Modes](../../src/server/leo_server/nodes/mode_manager/modes.py) · [Node](../../src/server/leo_server/nodes/mode_manager/node.py) |
| Web UI and monitor | Input, mode, map, preview, node graph, rates, and connection status | Check the age of the last response. Mechanical operation requires bench verification. [Web UI](../../src/server/leo_server/nodes/web_ui/node.py) · [Monitor](../../src/server/leo_server/nodes/monitor/node.py) |
| Simulator | Shared protocol, virtual motion, scan, camera, and ground-truth pose | Physical power, linkage travel, USB latency, and actuator limits require hardware tests. [Simulator](../../src/client/leo_client/sim/hardware.py) |

## Integration priorities

1. **Steering.** Confirm the wiring, ADC span, and stops. Implement a dedicated driver that inhibits traction on feedback loss. Verify centering and behavior when the sensor disconnects.
2. **Measurements.** Add separate IMU and encoder timestamps, stale-data detection, variances, and packet-loss tests. Track commanded and measured speeds independently.
3. **Sensor frames.** Measure laser height, head-axis offsets, and camera intrinsics. Check a straight run and a turn, then enable new odometry sources individually.
