# Drive Kinematics Example

This example shows the `drive_kinematics` component:

1. **Differential drive**: motor speeds for driving straight, turning and
   turning in place on a power chair's geometry (geared, one motor mirrored),
   with a motor speed limit that slows the chair on the same path.
2. **Omni-wheel drive**: a three-wheel "kiwi" base moving forward, sideways and
   turning, and the body velocity recovered from its motor speeds.
3. **Odometry**: a differential base's pose from its motors' angles over a
   quarter circle.

## How to use example

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to build projects.

## Example Output

```
I: === Differential drive ===
I: forward 0.4 m/s   -> left 42.35 rad/s, right -42.35 rad/s
I: turn in place     -> left -29.65 rad/s, right -29.65 rad/s
I: arc (limited)     -> left 43.46 rad/s, right -50.00 rad/s: Twist2d {vx: 0.44132918 m/s, vy: 0 m/s, wz: 0.110332295 rad/s}
I: === Omni-wheel drive ===
I: full rank: true
I: Twist2d {vx: 0.3 m/s, vy: 0 m/s, wz: 0 rad/s} -> -0.00, -5.20, 5.20 rad/s -> Twist2d {vx: 0.3 m/s, vy: -1.9868207e-09 m/s, wz: 9.934102e-09 rad/s} (residual 3.2141512e-17)
I: Twist2d {vx: 0 m/s, vy: 0.3 m/s, wz: 0 rad/s} -> 6.00, -3.00, -3.00 rad/s -> Twist2d {vx: 3.4412753e-09 m/s, vy: 0.3 m/s, wz: -9.934109e-09 rad/s} (residual 3.2049378e-17)
I: Twist2d {vx: 0 m/s, vy: 0 m/s, wz: 1 rad/s} -> 4.00, 4.00, 4.00 rad/s -> Twist2d {vx: -4.560784e-09 m/s, vy: 6.762888e-10 m/s, wz: 1 rad/s} (residual 1.6024689e-17)
I: === Odometry ===
I: after a quarter circle: Pose2d {x: 2.0000007450580455 m, y: 1.9999997970716163 m, yaw: 1.5707958528073505 rad}
```
