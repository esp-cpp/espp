Base Peripheral
***************

The `espp::BasePeripheral` class is a base class for all peripherals. It
provides a common interface for all peripherals and is used to access the
peripheral's registers. It is primarily designed to be used as a base class for
peripheral classes that communicate using I2C (address-based) or SPI (CS-based)
protocols.

The base class provides an interface for specifying different communications
functions that the peripheral may use, as well as providing some base
implementations for common functionality such as reading / writing u8 and u16
values from / to a register. The functions are in its `Config`, so a driver that
derives from it is not tied to one bus driver.

* Template parameters for the type of the register address, whether the bus has
  device addresses, and the byte order of register addresses and of data
* A `Config` with `probe`, `write`, `read`, `read_register` and
  `write_then_read`, of which a driver needs only some: without `read_register`,
  registers are read with `write_then_read`, or else with `write` and then
  `read`
* Functions to read and write one byte, two bytes or many bytes, with or without
  a register address
* Functions to set, clear and toggle bits in a register
* Errors in a `std::error_code`
* A recursive mutex, so that only one operation runs at a time

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/base_peripheral.inc
