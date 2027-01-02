Quaternion
**********

The `Quaternion` represents a rotation in 3D as a unit quaternion, with the
conventions ROS uses (REP-103): Hamilton quaternions stored as (w, x, y, z), a
right-handed frame, active rotations, and roll, pitch and yaw applied as
intrinsic Z-Y-X. It converts to and from axis-angle, rotation vectors, Euler
angles and rotation matrices, and provides the smallest rotation between two
directions, swing-twist decomposition, integration of a body-frame angular
velocity, and spherical linear interpolation.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/quaternion.inc
