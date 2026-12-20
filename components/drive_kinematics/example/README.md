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
I: arc (limited)     -> left 43.46 rad/s, right -50.00 rad/s: vx 0.441 m/s, wz 0.110 rad/s
I: === Omni-wheel drive ===
I: full rank: true
I: (0.3, 0.0, 0.0) -> -0.00, -5.20, 5.20 rad/s -> (0.300, 0.000, 0.000), residual 0.000
I: (0.0, 0.3, 0.0) -> 6.00, -3.00, -3.00 rad/s -> (0.000, 0.300, 0.000), residual 0.000
I: (0.0, 0.0, 1.0) -> 4.00, 4.00, 4.00 rad/s -> (0.000, 0.000, 1.000), residual 0.000
I: === Odometry ===
I: after a quarter circle: x 2.0000 m, y 2.0000 m, yaw 1.5708 rad
I: Drive kinematics example complete!
```
