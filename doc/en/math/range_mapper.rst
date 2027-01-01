Range Mapper
************

The `RangeMapper` provides a class which allows you to map from a configurable
input range to a standardized output range, which is [-1,1] unless it is
configured otherwise. It can be used for an input such as the axis of a
joystick, whose center is not in the middle of its range and which does not rest
at exactly the same value each time.

* `map()` turns an input value into an output value, and `unmap()` does the
  opposite; values outside of the range are clamped
* The input range is given by its `minimum`, `center` and `maximum`, and each
  side of the center is scaled by itself
* `center_deadband` maps all values near the center to the center of the output,
  and `range_deadband` those near the ends to the ends of the output
* `output_center` and `output_range` set the output range, and `invert_output`
  flips it
* If the center is equal to the minimum or the maximum, the output has only one
  side, such as [0,1]
* The types `FloatRangeMapper` and `IntRangeMapper`

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/range_mapper.inc
