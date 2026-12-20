# Geometry and kinematics

[Contents](README.md) · [TF in the running code](ros2.md)

## Chassis dimensions

| Parameter | Physical measurement | Use |
|---|---|---|
| Wheelbase | 187.5 mm under the robot's own weight, 189.0 mm with wheels hanging, equal on both sides | Start with 0.1875 m for kinematics. Recheck at operating weight |
| Front track | 185 mm at the front of the tread centerlines and 177 mm at the rear | Mean of 181 mm with steering straight |
| Rear track | 173 mm at the front of the tread centerlines and 182 mm at the rear | Mean of 177.5 mm. Check at the hubs |
| Tire diameter | 73.1 mm unloaded, 71.1 mm loaded | Measure rolling circumference over several turns |
| Front alignment | 1.5° toe-out per wheel, roughly 0° camber | Measured independently. The tread-end readings imply a different angle. Recheck on the bench |
| Wheel center height | 10 mm above the underside of the flat central chassis under load | Ride height varies with mass |
| Aluminum plate | 1.9 mm thick, 175 mm center section, 29 mm ends at 6.5° | The side bend starts 35.45 mm from the centerline and runs 9.26 mm along the surface at 17.5° |
| Sidewalls | 97.7 mm outside width, 1.5 mm wall thickness | Height 11.55 mm, dropping to 7.7 mm after the front bend |

In CAD the front tire centers are at X = −5.762 mm and the rear centers at X = 182 mm. This gives a 187.762 mm wheelbase, 182 mm front track, 190 mm rear track, and a wheel-center height of 7 mm. The rear track differs from the physical estimate by 12.5 mm. Use physical measurements for vehicle motion. The reference points below all use the same CAD geometry.

## Coordinate convention

In Blender, −X points forward, −Y points left, and +Z points up. Z = 0 lies on the underside of the aluminum plate. This guide puts **the origin B at the rear axle midpoint at hub height**, as used for the bicycle model. Confirm the physical origin of `base_link` during calibration.

B uses forward, left, and up. Convert points from Blender millimeters to meters with

```text
x_B = (182 − X_CAD) / 1000
y_B =      −Y_CAD  / 1000
z_B = (Z_CAD − 7)  / 1000
```

For directions, apply only a rotation of π about Z. For an origin on the floor beneath the rear axle, add the measured axle height above the floor to the B heights. Measure loaded axle height directly.

## CAD v121 reference points

The table uses world-space bounds centers, with steering straight and the head in its neutral pose. The tilt axis is represented at the vehicle center plane between its coaxial supports. Values are rounded and reflect the CAD assembly.

| Reference point | Blender XYZ, mm | B forward / left / up, m |
|---|---|---|
| Front wheels, left / right | −5.76 / ∓91 / 7 | 0.18776 / ±0.091 / 0 |
| Rear wheels, left / right | 182 / ∓95 / 7 | 0 / ±0.095 / 0 |
| YDLIDAR housing center | 18.40 / 0 / 74.35 | 0.16360 / 0 / 0.06735 |
| Yahboom PCB center | 45.34 / −16.94 / 7.85 | 0.13666 / 0.01694 / 0.00085 |
| Encoder disk on shaft axis | 23.09 / 0 / 18.98 | 0.15891 / 0 / 0.01198 |
| Optical fork housing center | 23.09 / 0 / 9.45 | 0.15891 / 0 / 0.00245 |
| 550 motor can midpoint | 107.40 / 24.80 / 19.78 | 0.07460 / −0.02480 / 0.01278 |
| Steering horn pivot screw | 61.63 / 35.84 / 8.55 | 0.12037 / −0.03584 / 0.00155 |
| Steering servo saver ball | 22.05 / 33.19 / 16 | 0.15995 / −0.03319 / 0.00900 |
| DS3225MG pan horn center | 91.75 / 0 / 106.05 | 0.09025 / 0 / 0.09905 |
| MG995 B tilt axis | 111.75 / 0 / 121.85 | 0.07025 / 0 / 0.11485 |
| OV5640 front lens | 39.82 / −0.84 / 125.64 | 0.14218 / 0.00084 / 0.11864 |

For repeat measurements, use `F_tire`, `R_tire` and their copies, `YDLIDAR_T_MINI_SUPPLIED_UNSCALED`, `YAHBOOM_YB_MRA02_V1p0_PCB_31p1x24p6x1p6`, `ENCODER_DISC_D22_100_LINES_T0p3_BORE5`, `ENCODER_U_SENSOR`, `horn screw`, `R_SERVO_INPUT_BALL_NO_SERVO`, both `DS_R003B_HORN_2-arm_round_arm_round` objects, and `OV5640_SEMITRANSPARENT_FRONT_LENS`. Transform the `bound_box` corners using `matrix_world`. The local object origin may be offset.

## Head transforms

With parallel reference axes at the neutral pose:

```text
B → pan                      (+0.09025, 0, +0.09905) m
pan → tilt                   (−0.02000, 0, +0.01580) m
tilt → front lens            (+0.07193, +0.00084, +0.00379) m
p = p_pan + Rz(pan) · (d_pan_tilt + Ry(-tilt) · d_tilt_lens)
```

Pan rotates about the vertical axis and tilt about the transverse axis. Positive rotation about +Y pitches +X downward. Leo reports positive head tilt upward, so the camera transform uses the negative of that joint angle. The steering output shaft is transverse. The motor and center shaft are longitudinal. Locate the camera's optical center and add `camera_optical_frame` with Z forward, X right, and Y down. Measure the lidar scan-plane height and the IMU die axes separately.

## Steering and odometry

The horn and tie rod measure 15 mm and 37 mm between joint centers. The steering posts are 42.2 mm apart and the crossbar uses the outer holes. For equivalent front steering angle δ and rear-axle midpoint speed v, the bicycle model uses ω = v · tan(δ) / L. With L = 0.1875 m, v = 0.4 m/s, and δ = 0.30 rad, ω is about 0.660 rad/s. The outdated L = 0.16 m yields 0.773 rad/s, 17.2% higher.

For turning radius R = L / |tan δ| and front track T, the inner and outer wheel angle magnitudes are atan(L / (R ∓ T/2)). This is ideal Ackermann geometry. Measure both sides with their free play and zero offset. Calibrate horn angle against equivalent steering angle δ.

The shaft carries one disk with 100 lines. If N is the number of registered events per disk revolution, i is shaft revolutions per wheel revolution, and C is rolling circumference, then Δs = C · Δticks / (N · i). Determine N for the selected edges. A single pulse stream leaves direction and individual left/right wheel motion ambiguous.
