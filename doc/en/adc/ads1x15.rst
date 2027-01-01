ADS1x15 I2C ADC
***************

The `Ads1x15` provides a class for communicating with the ADS1x15 (ADS1015 and
ADS1115) family of I2C ADC chips with configurable gain and sampling rate. It
talks to the chip through the `write` and `read` functions in its configuration.

* `sample_mv()` samples one channel, 0 to 3, and returns its voltage in mV. It
  starts one conversion, and blocks until it is done
* Construct it with an `Ads1015Config` or an `Ads1115Config`, for the chip that
  you have
* `Gain` for input ranges from ±0.256 V to ±6.144 V (the default)
* Sampling rates from 128 to 3300 samples per second for the ADS1015
  (`Ads1015Rate`), and from 8 to 860 for the ADS1115 (`Ads1115Rate`)

.. ------------------------------- Example -------------------------------------

.. toctree::

   ads1x15_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ads1x15.inc
