# ROS 2, transport, and mapping

[Contents](README.md) · [Geometry](geometry.md) · [Bench checks](commissioning.md)

A Python client runs on the robot. The launch file starts ROS 2 and static transforms on a separate machine. The bridge connects ROS to the client. Before integrating another controller, identify the current command publisher and confirm the message type. [Launch](../../src/server/launch/leo.launch.py) · [Bridge](../../src/server/leo_server/nodes/robot_bridge/node.py)

## Session and timing

| Flow | Listener | Payload |
|---|---|---|
| REQ → REP, TCP 5551 | Server | Session request from Pi, client configuration, and stream ports. HANDSHAKE_PORT is fixed in the protocol |
| PUB → SUB, TCP 5550 | Server | Client Telemetry, timestamp, sequence, actuator state, fresh scans and JPEG frames, rates, and optional fields |
| PUB → SUB, TCP 5552 | Pi | Server Command packets. The server needs a return route to the Pi |

5550 and 5552 come from the old profile. Verify the actual session, interfaces, and access rules. Wire messages use MessagePack. [Protocol](../../src/shared/leo_protocol/protocol.py) · [Client link](../../src/client/leo_client/link.py) · [Server link](../../src/server/leo_server/nodes/robot_bridge/link.py)

The client sends scan and JPEG data when their timestamps change. ClockSync estimates the offset between the Pi monotonic clock and ROS time from the minimum difference over a window of up to 15 samples and accounts for clock steps. Scan and image timestamps use converted capture time. Head state and applied commands use the bridge clock. Measure the timing difference between image and TF when the camera moves. [ClockSync](../../src/server/leo_server/nodes/robot_bridge/clock_sync.py)

## Topics and services

| Interface | Type | Data flow and meaning |
|---|---|---|
| `/teleop/input` | std_msgs/String | web_ui → mode_manager, operator input |
| `/cmd/drive` | Drive | mode_manager → robot_bridge, speed in m/s and steering angle in rad |
| `/cmd/head` | sensor_msgs/JointState | mode_manager → bridge. The first two position values are head_pan and head_tilt in rad. The wire protocol uses degrees |
| `/robot/applied` | Drive | Bridge → odometry, commands after client-side limiting. Actual displacement is unmeasured |
| `/joint_states` | sensor_msgs/JointState | Bridge → mode_manager, two head axes inferred from commands |
| `/scan` | sensor_msgs/LaserScan | Bridge → odometry, mode_manager, web_ui, slam_toolbox. Frame laser, meters and radians |
| `/camera/image/compressed` | sensor_msgs/CompressedImage | Bridge → vision and web_ui, JPEG in camera frame |
| `/vision/persons` | std_msgs/String | vision → mode_manager, JSON detections and frame data |
| `/imu` | sensor_msgs/Imu | Bridge → odometry when gyro_z is present. Populates angular_velocity.z in base_link. The hardware client currently supplies no readings |
| `/odom` | nav_msgs/Odometry | odometry → pose consumers, parent odom and child base_link |
| `/map` | nav_msgs/OccupancyGrid | slam_toolbox → web_ui and RViz in mapping mode |
| `/odometry/reset` | std_srvs/Trigger | mode_manager → odometry, clears scan history and retains pose |
| `/robot/status` | std_msgs/String | Bridge → odometry and web_ui, module status and response age |
| `/leo/mode`, `/leo/ui` | std_msgs/String | mode_manager → web_ui, active mode and interface state |
| `/leo/robot_ip_set`, `/leo/robot_ip` | std_msgs/String | web_ui → bridge and back, address change request and current address |
| `/leo/heartbeat`, `/leo/system_stats` | std_msgs/String | Nodes and bridge → monitor. Web UI also consumes system statistics |
| `/sim/ground_truth` | std_msgs/String | Bridge publishes a simulator reference pose for odometry comparisons when available |

**Drive** uses AckermannDriveStamped with drive.speed and drive.steering_angle when ackermann_msgs is installed. The TwistStamped fallback uses linear.x for speed and **angular.z for steering angle in radians**. Forwarding a yaw rate directly to this field would command the wrong angle. A cmd_vel adapter needs δ = atan(L · ω / v) with explicit handling of zero speed, reverse, and steering limits. The platform has no turn-in-place motion. [Message adapter](../../src/server/leo_server/common/drive.py)

## Published TF tree

```text
map                          slam_toolbox in teleop_slam
└── odom                     map correction
    └── base_link            odometry, planar x, y, yaw
        ├── laser            static launch transform
        └── head_base        static launch transform
            └── head_yaw     robot_bridge, Rz(pan)
                └── camera   robot_bridge, Ry(-tilt)
```

Dynamic rotations go to /tf and static offsets to /tf_static. Both dynamic head links have zero translation, so the camera stays at the head origin in TF during motion. The geometry guide gives the physical offsets. The current launch has no separate IMU, wheel, encoder disk, camera optical, or ground projection frames. [CAD reference points](geometry.md)

## Mapping pipeline

1. The lidar driver starts with /dev/ydlidar and uses the last port returned by the SDK if it lists any. Verify port selection with multiple USB devices present. It computes angle = sign × raw − zero. The grid covers [−π, π) with constant spacing and retains the closest valid point per bin. Empty bins are NaN. [Driver](../../src/client/leo_client/hardware/lidar.py) · [Grid](../../src/client/leo_client/hardware/scan_grid.py)
2. Odometry predicts motion from /robot/applied and matches consecutive scans. The local matcher has no explicit lidar-offset compensation through TF. Check systematic errors on a curve, particularly with the scanner mounted forward. [Odometry node](../../src/server/leo_server/nodes/odometry/node.py) · [Tracker](../../src/server/leo_server/nodes/odometry/tracker.py)
3. In teleop_slam the manager starts slam_toolbox. The map → odom correction needs /scan and the odom → base_link → laser chain at the scan timestamp. A map is expected in mapping mode. Save the map before leaving that mode. [SLAM process](../../src/server/leo_server/nodes/mode_manager/slam_process.py)
4. The bridge polls every 10 ms and repeats commands every 20 ms. The client watchdog tracks packet arrivals. If command production stops and the bridge continues repeating the previous command, packet freshness alone cannot ensure a stop.

## Outdated repository profile

Use this table to diagnose launch discrepancies. Check LEO_CONFIG and the live node parameters before testing. [robot.yaml](../../config/robot.yaml)

| Section | Profile at 8c28ec0 | Verify on the robot |
|---|---|---|
| geometry | L 0.160 m, laser (0.080, 0, 0.120) m, yaw 0, head_base (0.120, 0, 0.170) m | Measured L of 0.1875 m, frame origin, lidar axis, beam height and zero |
| client.servos | Shared 250 Hz. CH0 ESC, CH1 steering, CH2 pan, CH3 tilt. Pulse ranges 1000–2000, 1000–2000, 300–1800, and 1000–2000 µs respectively | Limits for each device. The CH1 driver supplies PWM and the steering assembly requires TB6612 control |
| client.calibration | Tilt increases upward. Lower and upper servo angles equal zero plus the minimum and maximum command offsets respectively. Pan and tilt zeros 135° and 15°, command limits ±135° and −10…75°, inverted steering limited to 0.5 rad, neutral throttle 0.05 | Physical stops, signs, and neutral |
| client.lidar | 230400 baud, 10 Hz, 360 rays, 0.02–6 m, inverted sign, zero −90°, mask 150° through −150° below 0.12 m | Scanner type, direction, and obstruction by the head |
| client.camera | 640 × 480, 30 fps, JPEG 70, imx290 profile | Actual sensor and capture rate |
| client / modes / odometry | Client command loop 100 Hz, telemetry 30 Hz, modes and odometry 50 Hz, watchdog 100 / 500 ms. IMU, encoder, and visual sources disabled | Observed rates and delays |
| slam_toolbox | 0.05 m cells, 0.08–6 m range, 0.5 s map update interval | Scale and timestamp alignment |
| web_ui / monitor | HTTP 8080 / 8081 | Active addresses and trusted network reachability |
