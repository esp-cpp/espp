Angles
******

Helpers for angles in radians: wrap to [-pi, pi] (`wrap_angle`) or [0, 2 pi)
(`wrap_angle_positive`), the shortest signed rotation between two angles
(`angle_difference`), unwrapping a reading against a reference so it reads
continuously across +-pi (`unwrap_angle`). Degree / radian conversion
(`deg_to_rad`, `rad_to_deg`) is in :doc:`fast_math`.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/angle.inc
