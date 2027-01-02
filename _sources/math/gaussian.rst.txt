Gaussian
********

The `Gaussian` class provides an implementation of the gaussian function:

.. math::

   y(t)= \alpha e^{ -\frac{ (t-\beta)^2 }{ 2\gamma^2 } }

The class allows for dynamically changing the :math:`\alpha`, :math:`\beta`, and
:math:`\gamma` parameters.

* `at()`, or calling the object, evaluates the function at `t`
* `alpha` is the largest output (1 by default), `beta` is where it is reached
  (0.5 by default, the middle of the range from 0 to 1), and `gamma` is the
  width: a small one gives a thin spike, a large one a wide wave
* `update()` changes all three, `set_alpha()`, `set_beta()` and `set_gamma()`
  one of them

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/gaussian.inc
