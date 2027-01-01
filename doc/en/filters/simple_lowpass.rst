Simple Lowpass Filter
*********************

The `SimpleLowpassFilter` class provides an implementation of a simple moving
average filter with a configurable time constant. Each output is a weighted
average of the new input and the previous output.

* `update()`, or calling the object, takes the next sample and returns the
  filtered one
* The filter measures the time between two calls itself, so they do not have to
  come at a fixed rate: the more time has passed, the more the new input counts
* The time constant is in seconds, and can be changed with
  `set_time_constant()`; a larger one smooths more
* `reset()` sets the output back to zero

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/simple_lowpass_filter.inc
