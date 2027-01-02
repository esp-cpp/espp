HID Service
***********

The `HidService` implements the standard BLE HID service, providing dynamic and
configurable HID input, output, and feature reports from a BLE peripheral to a
BLE central. It is designed to be used with a NimBLE host stack.

- `init()` creates the service on a server, for example the one of a
  `BleGattServer`.
- `set_report_map()` sets the HID report descriptor, `set_info()` the country
  code and the flags.
- `input_report()`, `output_report()` and `feature_report()` create the
  characteristic for a report id, or return the one which is there already.
- `remove_input_report()`, `remove_output_report()` and
  `remove_feature_report()` delete them again.

The device information and battery services are not part of it: `BleGattServer`
has them.

.. ------------------------------- Example -------------------------------------

.. toctree::

   hid_service_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/hid_service.inc
