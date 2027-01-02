Battery Service
***************

The `BatteryService` implements the standard BLE battery service, providing
battery state information from a BLE peripheral to a BLE central. It is part of
the `ble_gatt_server` component and is designed to be used with a NimBLE host
stack.

- `BleGattServer` creates one by itself; `BleGattServer::battery_service()`
  returns it. For a server of your own, `init()` creates the service.
- `set_battery_level()` sets the level in percent, limited to 100, and notifies
  the clients.
- `get_battery_level()` returns the level which was set last.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/battery_service.inc
