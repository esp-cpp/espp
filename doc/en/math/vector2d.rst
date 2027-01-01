Vector2d
********

The `Vector2d` provides a container for a 2-dimensional vector with associated
math operations implemented. Its floating point math runs in its own type, so a
`Vector2d<double>` computes in double.

* Element access with `x()`, `y()`, `[]` and `to_array()`
* Arithmetic with vectors and scalars; dividing by 0 leaves the vector unchanged
* `dot()`, `cross()` (a scalar in 2D), `scaled()` (element by element) and
  `perpendicular()`
* `magnitude()`, `magnitude_squared()` and `distance()`, and `inv_magnitude()`,
  which is a fast approximation
* `normalized()`, `projected_onto()` and `rotated()`
* `angle()` and `signed_angle()` between two vectors, in radians
* `is_near()` compares with a tolerance
* The types `Vector2f`, `Vector2f64`, `Vector2i` and `Vector2u8`, and printing
  with `libfmt`

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/vector2d.inc
