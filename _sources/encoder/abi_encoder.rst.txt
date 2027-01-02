ABI Encoder
***********

The `AbiEncoder` is a configurable container wrapping the `pulse
count
<https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/pcnt.html>`_
ESP peripheral API as it would be configured for an incremental encoder with
quadrature output (see `Wikipedia
<https://en.wikipedia.org/wiki/Incremental_encoder>`_). The AbiEncoder can be
configured to be either `LINEAR` or `ROTATIONAL`, and provides access to the
current `count` of the encoder (including overflow and underflow).

* `get_count()` returns the signed count, which goes on beyond the limits of the
  hardware counter (`high_limit` and `low_limit`)
* `EncoderType::ROTATIONAL` also has `get_revolutions()`, `get_radians()` and
  `get_degrees()`, from the `counts_per_revolution` in the `Config`
* `start()`, `stop()` and `clear()`; a stopped encoder keeps its count
* Glitch filter in the hardware for short pulses: `Config::max_glitch_ns`

The index signal (I or Z) is not used yet, even if `i_gpio` is set.

Code examples for the ABI Encoder are provided in the `encoder` example folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   encoder_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/abi_encoder.inc
