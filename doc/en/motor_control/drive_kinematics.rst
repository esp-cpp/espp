Drive Kinematics APIs
*********************

Drive Kinematics
----------------

The `drive_kinematics` component converts between a mobile base's body velocity
and its motors' speeds, and integrates the base's pose from its motors (wheel
odometry), in ROS's frames and SI units (REP-103):

* `DiffDriveKinematics`: two driven wheels on one axle, with gearing, motor
  mounting direction and a motor speed limit that keeps the path's curvature.
* `OmniDriveKinematics`: N omni (or mecanum-like) wheels, inverse by projection
  and forward by least squares, with a residual that measures slip.
* `PlanarOdometry`: a pose integrated exactly over each step (the SE(2)
  exponential), and `DiffDriveOdometry`, which feeds it from two motor angles.

It is header-only and allocation-free, and is part of espp's host library. It
pairs with the :doc:`trajectory_planner`, which shapes the body velocity a
stick asks for before the kinematics turn it into motor speeds. Its planar
types, `Twist2d` and `Pose2d`, and the angle helpers come from the math
component (:doc:`../math/pose2d`, :doc:`../math/angle`).

From Python (the `espp` package), all of it is available as `espp.DiffDriveKinematics`,
`espp.OmniDriveKinematics3` / `espp.OmniDriveKinematics4`, `espp.PlanarOdometry`,
`espp.DiffDriveOdometry`, `espp.Pose2d` / `espp.Twist2d` and `espp.wrap_angle` and
its friends, with points as `(x, y)` tuples.

.. ------------------------------- Example -------------------------------------

.. toctree::

   drive_kinematics_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/diff_drive_kinematics.inc
.. include-build-file:: inc/omni_drive_kinematics.inc
.. include-build-file:: inc/planar_odometry.inc
