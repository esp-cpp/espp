Biquad Filter
*************

The `BiquadFilterDf1` and `BiquadFilterDf2` classes provide an implementation of
a `Digital Biquad Filter
<https://en.wikipedia.org/wiki/Digital_biquad_filter>`_, in the `Direct Form 1`
and the `Direct Form 2`. Each new output is calculated from the last three
inputs and the last two outputs.

* Both are made from a `TransferFunction<3>`, or from the coefficients and a
  gain, and divide the coefficients by the first `a` coefficient
* `update()` takes the next sample and returns the filtered one
* `BiquadFilterDf1` stores the last two inputs and outputs
* `BiquadFilterDf2` stores only two values, but has a higher risk of arithmetic
  overflow. It uses the optimized function of `esp-dsp`, and can also filter an
  array of samples in one call
* They are the sections of the `SosFilter` and the `ButterworthFilter`

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/biquad_filter.inc
