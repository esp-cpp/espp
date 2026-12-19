# Drive Kinematics Component

[![Badge](https://components.espressif.com/components/espp/drive_kinematics/badge.svg)](https://components.espressif.com/components/espp/drive_kinematics)

The `drive_kinematics` component converts between a mobile base's body velocity
and its motors' speeds, and integrates the base's pose from its motors (wheel
odometry). It is plain, header-only math with no allocation and no state beyond
its configuration, so it runs in a microcontroller's control loop and builds on
a PC (it is part of espp's host library).

Frames and units follow ROS (REP-103): x forward, y left, rotation
counter-clockwise seen from above, metres, radians and seconds. Motor speeds are
at the motor's output shaft, after the gearing, counter-clockwise looking at the
shaft positive: what a motor controller is told and reports.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Drive Kinematics Component](#drive-kinematics-component)
  - [DiffDriveKinematics](#diffdrivekinematics)
  - [OmniDriveKinematics](#omnidrivekinematics)
  - [PlanarOdometry and DiffDriveOdometry](#planarodometry-and-diffdriveodometry)
  - [Example](#example)

<!-- markdown-toc end -->

## DiffDriveKinematics

Two driven wheels on one axle. `motor_speeds(twist)` gives each motor's speed for
a body velocity (`Twist2d`: forward speed and turn rate), with the gear ratio
and each motor's mounting direction applied; `twist(motor_speeds)` goes back.
An optional motor speed limit scales both motors down together, so the base
keeps its path's curvature and slows down instead of turning differently.

## OmniDriveKinematics

A holonomic base on N omni (or mecanum-like) wheels, each placed in the body
frame and pushing along one direction. Inverse kinematics projects the body
velocity at each wheel's contact point onto its direction; forward kinematics is
the least-squares fit over all the wheels, whose residual measures how much the
wheels disagree (slip). `is_full_rank()` says whether the layout can move in
every direction.

## PlanarOdometry and DiffDriveOdometry

`PlanarOdometry` integrates body displacements (or velocities over a time step)
into a pose, exactly for a constant twist over each step (the SE(2) exponential),
so a steady arc does not depend on the step size. `DiffDriveOdometry` feeds it
from a differential drive's two multiturn motor angles, with `resync()` for when
a motor controller restarts and its angle with it.

## Example

The [example](./example) drives a differential base and an omni-wheel base
through a few motions and prints the motor speeds and the odometry.
