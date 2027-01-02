Transfer Function API
*********************

The `TransferFunction` struct provides a simple container for storing the A and
B coefficients of a transfer function. Its template parameter is the number of
coefficients of each kind, so a `TransferFunction<3>` is of second order.

* `b` and `a` are arrays of floats, which are zero if they are not given
* `BiquadFilterDf1`, `BiquadFilterDf2` and `SosFilter` are made from a
  `TransferFunction<3>`
* It can be printed with `libfmt`

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/transfer_function.inc
