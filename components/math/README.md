# Math Component

[![Badge](https://components.espressif.com/components/espp/math/badge.svg)](https://components.espressif.com/components/espp/math)

The `math` component provides various classes and static functions for commonly
used math operations.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Math Component](#math-component)
  - [Bezier](#bezier)
  - [Fast Math](#fast-math)
  - [Gaussian](#gaussian)
  - [Range Mapper](#range-mapper)
  - [Vector2d (2 Dimensional Vector)](#vector2d-2-dimensional-vector)
  - [Vector3d (3 Dimensional Vector)](#vector3d-3-dimensional-vector)
  - [Quaternion](#quaternion)
  - [Example](#example)

<!-- markdown-toc end -->

## Bezier

The `bezier` header provides a templated implementation of cubic bezier curves
and rational cubic bezier curves. Intended use for these templated functions is
on raw floating point values or on the associated Vector2d class.

## Fast Math

The `Fast Math` header provides a set of static functions which implement
optimized approximations of the following functions:

* fast_sqrt
* fast_ln
* fast_sin
* fast_cos

along with some utility functions:

* square (x^2)
* cube (x^3)
* sgn (sign of a number)
* round (round floating point value to nearest integer value)
* lerp (linear interpolate between two points)
* inv_lerp (inverse linear interpolate between two points)
* piecewise_linear (compute the piecewise linear interpolation between a set of points)

## Gaussian

The `gaussian` class provides an implementation of the gaussian function:

```math
   y(t)= \alpha e^{ -\frac{ (t-\beta)^2 }{ 2\gamma^2 } }
```

The class allows for dynamically changing the $\alpha$, $\beta$, and $\gamma$
parameters.

## Range Mapper

The `RangeMapper` provides a class which allows you to map from a configurable
input range to a standardized output range of [-1,1].

## Vector2d (2 Dimensional Vector)

The `Vector2d` provides a container for a 2-dimensional vector with associated
math operations implemented.

## Vector3d (3 Dimensional Vector)

The `Vector3d` provides a container for a 3-dimensional vector: element access,
arithmetic, dot and cross products, normalization, projection and the angle
between two vectors.

## Quaternion

The `Quaternion` represents a rotation in 3D as a unit quaternion, with the
conventions ROS uses (REP-103): Hamilton quaternions stored as (w, x, y, z), a
right-handed frame, active rotations (`rotate(v)` computes q v q*), and roll,
pitch and yaw applied as intrinsic Z-Y-X (as tf2's `setRPY` / `getRPY`).

It converts to and from axis-angle, rotation vectors, Euler angles and rotation
matrices, and provides:

* `from_two_vectors`: the smallest rotation taking one direction to another,
  e.g. a body's tilt from the gravity vector its accelerometer measures
* `swing_twist`: a rotation split into a twist about a direction and a swing
  that tilts it, e.g. the turn about the vertical and the tilt (the twist is the
  heading for a level body, but not the Euler yaw once it tilts)
* `integrated`: the rotation advanced by a body-frame angular velocity (a
  gyroscope's reading) over a time step
* `slerp`: spherical linear interpolation
* `angle_to`: the angle between two rotations, whatever their signs

`Quaternion::Euler`, `AxisAngle` and `SwingTwist` are `espp::EulerAngles<T>`,
`espp::AxisAngle<T>` and `espp::SwingTwist<T>`.

Both are in the Python bindings for float and double: `espp.Vector3d_float` /
`espp.Vector3d_double` and `espp.Quaternion_float` / `espp.Quaternion_double`,
with `EulerAngles_*`, `AxisAngle_*` and `SwingTwist_*`.

## Example

The [example](./example) showcases some of the math functionality provided by
the `math` component.

