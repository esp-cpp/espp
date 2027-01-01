PI4IOE5V I/O Expander
*********************

The PI4IOE5V is an I2C GPIO expander with 8 pins, interrupts, and configurable
pull-up and pull-down resistors. The `Pi4ioe5v` class configures, reads and
writes the pins. Its register layout is the one of the PI4IOE5V6408. It talks to
the chip through the `write` and `write_then_read` functions in its `Config`, so
it is not tied to one I2C driver.

Features:

* `set_direction()` and `get_direction()` set and read the direction of the pins
  (1 = output, 0 = input).
* `output()` writes all output pins at once. `set_pins()` and `clear_pins()`
  change only the pins in the mask.
* `get_pins()` reads the pins, `get_output()` reads back the output register.
* `set_pull_resistor_for_pin()` selects a pull-up, a pull-down or no resistor.
* `set_output_high_impedance()` selects the outputs which are not driven
  (high impedance, high-Z).
* `set_interrupt_mask()`, `set_input_default()` and `get_interrupt_status()`
  select the pins with an interrupt, the level from which a change triggers it,
  and read which pins have triggered.
* `reset()`, `get_chip_id()`, `get_manufacturer_id()` and
  `get_firmware_revision()` reset and identify the chip.
* `ADDRESS_LOW` and `ADDRESS_HIGH` are the I2C addresses for the two levels of
  the address pin.

.. ------------------------------- Example -------------------------------------

.. toctree::

   pi4ioe5v_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/pi4ioe5v.inc


