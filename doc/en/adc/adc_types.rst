ADC Types
*********

Simple container for data associated with an ADC channel configuration,
including the unit, the channel, and the attenuation desired.

* `AdcConfig` describes one channel. `OneshotAdc` and `ContinuousAdc` take a list
  of them in their `Config`, and one of them to say which channel to read
* Two of them can be compared with `==` and `!=`
* `AdcConfig`, `adc_unit_t`, `adc_channel_t` and `adc_atten_t` can be printed with
  libfmt

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/adc_types.inc
