# Commissioning and calibration

[Contents](README.md) · [ROS 2 interfaces](ros2.md) · [Driver support](support.md)

## 1. Before power-up

- Disconnect traction power and put the chassis on stands. Confirm the encoder disk clears the optical fork and brace, and that wiring clears the gears and suspension. Move the steering linkage by hand without loading the gearbox.
- Check camera flex orientation at both ends. Clear the wires near the bolt in front of the Pi. Leave slack for head movement. Inspect the panel USB-C mount and nuts.
- Trace ground, VCC, V+, ESC leads, and all five steering wires. Verify computer and servo power separately. Use the simulator and a stationary bench until the steering driver and ESC neutral are verified. The client initializes outputs when it opens the PWM board.

## 2. Run the simulator

Follow the project build instructions. From the repository root on the server after colcon build, run the commands below. [Project setup](../../README.md)

```bash
source /opt/ros/humble/setup.bash
source src/server/install/setup.bash
export LEO_CONFIG="$PWD/config/robot.yaml"
ros2 launch leo_server leo.launch.py sim:=room
```

This uses the repository profile to reproduce the software layout. Keep the physical client disconnected while simulating. In a separate terminal with the same ROS environment:

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /cmd/drive -v
ros2 topic echo /robot/status --once
ros2 topic echo /robot/applied --once
ros2 topic echo /joint_states --once
ros2 topic hz /scan
ros2 topic hz /camera/image/compressed
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo head_base camera
ros2 run tf2_ros tf2_echo odom base_link
```

The hz and tf2_echo commands run continuously. Stop each with Ctrl+C. In teleop_slam also check `ros2 run tf2_ros tf2_echo map odom` and `ros2 topic info /map -v`. Set the RViz fixed frame to map when mapping, or odom for local checks outside SLAM. The /imu topic may appear with no messages.

## 3. Check the physical robot

1. On the Pi, use `lsusb` and `ls -l /dev/serial/by-id/` if the directory exists. Use `rpicam-hello --list-cameras` if installed. Record the camera sensor and interface. Check that the lidar SDK selects the right serial device with the IMU connected.
2. Prepare a verified profile in the project's config directory. Launch resolves the source root from that directory's parent. On the server, set LEO_CONFIG to the profile's absolute path and run `ros2 launch leo_server leo.launch.py`. On the Pi, run `python -m leo_client --server SERVER_HOST` in the prepared environment, using the server address. Check the return route and telemetry freshness.
3. With traction disconnected, place a flat target straight ahead. The front return should read near angle zero, with positive angles to the left. For 360 rays starting at −π, index 180 points forward. Verify the total yaw offset across the driver and static TF.
4. Move the head in small steps and check pan and tilt signs, physical stops, cable slack, and lens shift relative to a fixed target. Record IMU orientation from the board marking and verify it against known tilts once the driver is available.
5. With wheels raised, check the ESC neutral and traction cutoff after link loss. Test loss of the command source while the bridge is still running. Confirm the stop behavior and steering before a driving trial.
6. Measure loaded wheelbase and track, then roll several wheel revolutions over a measured distance. Record disk counts over that distance when available. Run a marked straight segment and curves both ways at low speed. Compare /odom and the map to the floor markings. Change one parameter at a time.

Record data on the server:

```bash
ros2 bag record /tf /tf_static /scan /odom /cmd/drive /robot/applied \
  /cmd/head /joint_states /robot/status /camera/image/compressed
```

Add /imu once it provides readings. Record the code revision, profile, load, tire condition, test layout, and direction for each trial.

## Measurement log

| Quantity | Method | Used for |
|---|---|---|
| Wheelbase and rear axle height | Both sides on level ground at operating weight | Kinematics and origin B |
| Laser alignment, beam height, yaw | Rotor axis, horizontal target, and a wall ahead | base_link → laser |
| Camera position | Fixed target at multiple pan/tilt angles and lens calibration | Pan and tilt offsets, optical TF, CameraInfo |
| IMU orientation | Mounting orientation, stationary readings, and controlled rotations | Future imu_link, gyro_z sign and bias |
| Steering ADC | Center, intermediate points, and safe endpoints on both sides | ADC-to-angle conversion and out-of-range handling |
| Events per meter | Roll a measured distance, record the selected edges, repeat in reverse | Future measured speed |
