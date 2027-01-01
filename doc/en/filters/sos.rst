Second Order Sections (SoS) Filter
**********************************

The `SosFilter` class provides an implementation of a Second Order Sections
(SoS) filter. For more information please see `series second-order sections
<https://www.dsprelated.com/freebooks/filters/Series_Second_Order_Sections.html>`_
as well as `Digital Biquad Filter
<https://en.wikipedia.org/wiki/Digital_biquad_filter>`_.

* A filter of a higher order is split into biquad filters, and each sample goes
  through all of them in order
* The number of sections and their implementation, `BiquadFilterDf1` or
  `BiquadFilterDf2`, are template parameters
* It is made from an array with a `TransferFunction<3>` for each section
* `update()`, or calling the object, takes the next sample and returns the
  filtered one

The `ButterworthFilter` derives from it, and calculates the sections itself.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/sos_filter.inc
