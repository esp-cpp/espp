Vector3d
********

The `Vector3d` provides a container for a 3-dimensional vector with associated
math operations implemented: element access, arithmetic, dot and cross products,
normalization, projection and the angle between two vectors.

* Element access with `x()`, `y()`, `z()`, `[]` and `to_array()`
* Arithmetic with vectors and scalars; dividing by 0 leaves the vector unchanged
* `dot()`, `cross()` (right-handed: x cross y is z) and `scaled()` (element by
  element)
* `magnitude()`, `magnitude_squared()` and `distance()`
* `normalized()`, `projected_onto()`, and `angle()` between two vectors, in
  radians
* `is_near()` compares with a tolerance
* The types `Vector3f`, `Vector3f64` and `Vector3i`, and printing with `libfmt`

It does not assume a frame. The `Quaternion` rotates these vectors.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/vector3d.inc
