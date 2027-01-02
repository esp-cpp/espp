Bezier
******

The `bezier` header provides a templated implementation of cubic bezier curves
and rational cubic bezier curves. Intended use for these templated functions is
on raw floating point values or on the associated Vector2d class.

* A curve has four control points. It starts at the first and ends at the last
  one
* A rational curve has a weight for each control point as well; it is made with
  a `WeightedConfig` in place of a `Config`
* `at()`, or calling the object, returns the point of the curve at `t`, from 0
  to 1

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/bezier.inc
