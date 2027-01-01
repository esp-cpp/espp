Lowpass Filter
**************

The `LowpassFilter` class provides an implementation of a digital lowpass
infinite impulse response (IIR) filter, which leverages the hardware
acceleration provided by `esp-dsp <https://github.com/espressif/esp-dsp>`_ and
which leverages the vector instructions on the espressif processors.

* The `Config` has the cutoff frequency, normalized to the sample frequency, and
  the quality (Q) factor; `configure()` changes them later
* `update()` takes one sample and returns the filtered one, or filters an array
  of samples in one call
* `reset()` sets the state of the filter to zero

On the ESP32, the arrays have to be aligned to 16 bytes, with
`__attribute__((aligned(16)))`.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/lowpass_filter.inc
