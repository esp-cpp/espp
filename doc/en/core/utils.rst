Utilities
*********

The `utils` component has small helpers that several other components use.

* ``bitmask_operators.hpp`` lets the values of a scoped enum (`enum class`) be used as flags, once
  `enable_bitmask_operators` is specialized for it: ``|`` and ``^`` combine them, ``&`` tells
  whether two have a flag in common, and `enum_has_flag()` whether all of a flag's bits are set.
* ``espp_chrono.hpp`` converts numbers to binary-coded decimal and back, as clock chips store them:
  `decimal_to_bcd()` and `bcd_to_decimal()`.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/bitmask_operators.inc
.. include-build-file:: inc/espp_chrono.inc
