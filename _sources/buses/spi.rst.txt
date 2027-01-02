SPI
***

The `spi` component provides a C++ wrapper around ESP-IDF's SPI master driver.

`Spi` owns the bus and `Spi::Device` owns attached peripherals on that bus.

- `add_device()` attaches a device, with its own chip-select pin, clock speed
  and SPI mode.
- `read()`, `write()` and `transfer()` are blocking, and can send a command and
  an address first.
- `transmit()` and `polling_transmit()` execute an ESP-IDF transaction of your
  own.
- `queue_transaction()` and `get_transaction_result()` are for transfers in the
  background.
- `acquire_bus()` reserves the bus for one device, as long as the returned
  `BusLock` lives.

.. toctree::

   spi_example

API Reference
-------------

.. include-build-file:: inc/spi.inc
