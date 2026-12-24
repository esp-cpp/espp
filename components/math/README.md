# Math Component

[![Badge](https://components.espressif.com/components/espp/math/badge.svg)](https://components.espressif.com/components/espp/math)

The `math` component provides various classes and static functions for commonly
used math operations.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Math Component](#math-component)
  - [Angles](#angles)
  - [Bezier](#bezier)
  - [Fast Math](#fast-math)
  - [Gaussian](#gaussian)
  - [Matrix](#matrix)
  - [Pose2d and Twist2d](#pose2d-and-twist2d)
  - [Range Mapper](#range-mapper)
  - [Units](#units)
  - [Vector2d (2 Dimensional Vector)](#vector2d-2-dimensional-vector)
  - [Vector3d (3 Dimensional Vector)](#vector3d-3-dimensional-vector)
  - [Quaternion](#quaternion)
  - [Example](#example)

<!-- markdown-toc end -->

## Angles

The `angle` header provides helpers for angles in radians: `wrap_angle` (to
[-pi, pi]), `wrap_angle_positive` (to [0, 2 pi)), `angle_difference` (the
shortest signed rotation between two angles), `unwrap_angle` (the same direction
nearest a reference, to follow a wrapped reading continuously or to read a
joint whose travel crosses +-pi). `deg_to_rad` / `rad_to_deg` are in `fast_math`.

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

## Matrix

The `Matrix<T, R, C>` is a small fixed-size, allocation-free matrix (stored row
by row) with what robot kinematics needs: products, transpose, determinant,
inverse, `solve` (LU with partial pivoting), `solve_symmetric` (for normal
equations, with symmetric pivoting that also detects rank loss) and
`damped_least_squares` (bounded steps near a singularity, for inverse
kinematics). 2x2 and 3x3 matrices multiply `Vector2d` and `Vector3d` directly;
`ColumnVector<T, N>` is an N x 1 matrix.

## Pose2d and Twist2d

`Pose2d` (x, y, yaw, in double) is a planar pose and a rigid 2D transform:
compose poses like frames (`a * b`), `inverse()`, `transform()` a point,
`between()` two poses, and move exactly along a constant-twist arc
(`moved_by()`, the SE(2) `exp()` / `log()`). `Twist2d` (vx, vy, wz, in float) is
a planar body velocity, or a displacement over a step. Both follow REP-103 (x
forward, y left, counter-clockwise positive) in SI units; `Pose2f` and
`Twist2f64` are the other precisions. The `drive_kinematics` component's
kinematics and odometry use them.

## Range Mapper

The `RangeMapper` provides a class which allows you to map from a configurable
input range to a standardized output range of [-1,1].

## Units

The `units` header has literals for writing a value in the unit it is known in,
metric or English: `310_mm`, `12.2_in`, `95_deg`, `450_lbf`, `3000_rpm`, `20_MHz`
(`using namespace espp::unit_literals;`). They become the plain number in SI units
wherever a float or a double is wanted, so they fit every `Config`, and cost nothing on
the microcontroller. Quantities of different kinds do not mix (`300_mm + 5_deg` does
not compile), and multiply and divide into others (`450_lbf * 6_in` is a torque).

For a number that is not in SI units, divide by the unit: `5.8_GHz / 1_MHz` for a field
in MHz, `x / 1_mm` to print millimetres. Do not give such a field the quantity itself;
its name or its comment says what it is in, so look at both.

## Vector2d (2 Dimensional Vector)

The `Vector2d` provides a container for a 2-dimensional vector: element access,
arithmetic, dot and (scalar) cross products, the perpendicular, normalization,
projection, rotation, and the signed and unsigned angle between two vectors. Its
floating point math runs in its own type, so a `Vector2d<double>` computes in
double.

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

