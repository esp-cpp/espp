Pose2d and Twist2d
******************

`Pose2d` is a planar pose (x, y, yaw), and also a rigid 2D transform: compose
poses like frames, invert them, transform points, find one pose relative to
another, and move along a constant-twist arc exactly (the SE(2) exponential and
logarithm). `Twist2d` is a planar body velocity, or a body displacement over
one step. Both follow REP-103 (x forward, y left, counter-clockwise positive)
and use SI units.

`Pose2d` is the double-precision `BasicPose2d<double>` and `Twist2d` the float
`BasicTwist2d<float>`; `Pose2f` and `Twist2f64` are the other precisions. The
drive kinematics and odometry (:doc:`../motor_control/drive_kinematics`) use them.

The `espp` Python package binds all four under the same names (`espp.Pose2d`,
`espp.Twist2d`, ...), with points as `(x, y)` tuples, as it does the angle
helpers (`espp.wrap_angle`, `espp.angle_difference`, ...).

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/pose2d.inc
.. include-build-file:: inc/twist2d.inc
