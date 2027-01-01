ADXL345 3-Axis Accelerometer
****************************

The `Adxl345` component provides an interface to the ADXL345 accelerometer,
which is a small, thin, low-power, 3-axis accelerometer with high resolution
(13-bit) measurement at up to ±16 g. It can be used in various applications such
as motion detection, orientation sensing, and gesture recognition. The component
talks to it over I2C, through the `write` and `read` functions in its `Config`.

* `read()` returns the acceleration along the three axes, in g
* Ranges from ±2 g to ±16 g and data rates from 0.10 Hz to 3200 Hz:
  `set_range()`, `set_data_rate()`
* FIFO of up to 32 samples: `set_fifo_mode()`, `set_fifo_num_samples()`,
  `read_all()`
* Interrupts for new data, the FIFO, taps, activity, inactivity and free fall,
  each on the INT1 or the INT2 pin: `configure_interrupt()`,
  `set_interrupt_mapping()`, `get_interrupt_source()`
* Power modes: `set_low_power()`, `set_sleep_mode()`, `set_auto_sleep()`,
  `set_measurement_mode()`

There are no functions yet for the thresholds and times of the tap, activity,
inactivity and free fall detection.

.. ------------------------------- Example -------------------------------------

.. toctree::

   adxl345_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/adxl345.inc
