BLE GATT Server
***************

The `BleGattServer` implements the standard BLE GATT server which has various
APIs for controlling the server and adding services. It automatically builds and
adds standard battery service and device information service. It is designed to
be used with a NimBLE host stack.

- `init()` initializes NimBLE and creates the server. Services of your own are
  added to `server()` after it, and before `start()`.
- `battery_service()` and `device_info_service()` are the two services it adds.
  `set_builtin_info_services_enabled()` switches them off, if called before
  `init()`.
- `set_advertisement_data()`, `set_scan_response_data()`, `start_advertising()`
  and `stop_advertising()` control the advertising.
- `set_callbacks()` sets callbacks for connections, disconnections, the
  authentication and the passkey.
- `set_security()`, `set_io_capabilities()` and the functions for the key
  distribution set how devices pair.
- `get_connected_device_infos()`, `get_connected_device_name()`,
  `get_connected_device_rssi()` and similar functions tell about the connected
  devices, `get_paired_devices()` about the paired ones.
- `disconnect_all()` disconnects all devices.
- `BleGattServerMenu` is a menu for the `cli` component.

There can be only one initialized `BleGattServer` at a time, because NimBLE has
a single GATT server. Call `deinit()` on the first one before `init()` on
another one.

.. ------------------------------- Example -------------------------------------

.. toctree::

   ble_gatt_server_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ble_appearances.inc
.. include-build-file:: inc/ble_gatt_server.inc
.. include-build-file:: inc/ble_gatt_server_callbacks.inc
.. include-build-file:: inc/ble_gatt_server_menu.inc
