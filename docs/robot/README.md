# LEO robot

LEO is a four-wheel-drive robot based on the WLtoys 144001, with Ackermann steering, a pan–tilt camera, and a rotating lidar. The Raspberry Pi 5 controls the onboard hardware and sends telemetry to a separate computer running ROS 2, odometry, computer vision, and mapping.

![Blender turntable of LEO with the lidar at the front, the pan–tilt camera in the middle, and the Raspberry Pi and wing at the rear](assets/leo-v121.gif)

The render uses Blender assembly v121. Print revision v121B adds local fastener clearances to the lower shell. The turntable shows the assembly in its neutral pose with the suspension and camera head fixed.

| Topic | Guide |
|---|---|
| Actuator and sensor positions, wheelbase, and coordinate conversion | [Geometry and kinematics](geometry.md) |
| Module placement, fasteners, power, and cable routing | [Hardware and wiring](hardware.md) |
| Available drivers and missing hardware integration | [Software support](support.md) |
| Commands, topics, timestamps, TF, and mapping | [ROS 2 interfaces](ros2.md) |
| Bench checks and measurements | [Commissioning and calibration](commissioning.md) |

## Sources and conventions

- **Measurements** come from the physical robot. Use a starting wheelbase of **187.5 mm under the robot's own weight**.
- **CAD dimensions** come from scene v121. A sensor housing center is a reference point until its sensing origin is measured. The physical build may differ from the scene.
- **Software support** is based on the code on branch `slam` at revision `8c28ec0`. Driver availability still requires bench verification.
- **The checked-in configuration is outdated.** [robot.yaml](../../config/robot.yaml) is the repository's launch profile. Its dimensions, limits, and hardware settings are listed separately to help diagnose the running system.
- **Ports, pins, channels, and wire colors are approximate.** Check the boards, trace each harness, and confirm the active client configuration before applying power. Raspberry Pi header numbers refer to physical pins, counted from pin 1.

## Before running on hardware

1. The installed five-wire steering servo needs motor control and position feedback. The client currently provides a PCA9685 PWM steering output.
2. Speed and head angles in telemetry come from commands. The IMU and optical encoder have yet to supply physical readings to the client.
3. Before mapping, verify the wheelbase, lidar position, and scan zero. Image projection into the map also requires head-axis offsets and camera calibration.
4. Verify the external servo supply and ESC power connections before attaching the shared harness.

[Project setup](../../README.md) · [Client and server architecture](../ARCHITECTURE.md) · [Profiling](../PROFILING.md)
