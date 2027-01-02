Butterworth Filter
******************

The `ButterworthFilter` class provides an implementation of a `Digital
Butterworth Filter <https://en.wikipedia.org/wiki/Butterworth_filter>`_,
implemented as biquad sections (second order sections). It is a lowpass filter.

* The order of the filter is a template parameter, and can be even or odd
* A second template parameter selects the implementation of the sections,
  `BiquadFilterDf1` (the default) or `BiquadFilterDf2`
* The coefficients are calculated from the `normalized_cutoff_frequency` in the
  `Config`, which is twice the cutoff frequency divided by the sample frequency
* `update()`, or calling the object, takes the next sample and returns the
  filtered one

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/butterworth_filter.inc
