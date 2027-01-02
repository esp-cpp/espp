Device Info Service
*******************

The `DeviceInfoService` implements the standard BLE device information service,
providing device information from a BLE peripheral to a BLE central. It is part
of the `ble_gatt_server` component and is designed to be used with a NimBLE host
stack.

- `BleGattServer` creates one by itself; `BleGattServer::device_info_service()`
  returns it. For a server of your own, `init()` creates the service.
- `set_device_info()` sets everything at once: the manufacturer name, the model
  and serial number, the software, firmware and hardware version, and the PnP
  (plug and play) ID. There is a function for each of them too, such as
  `set_manufacturer_name()`.
- `set_pnp_id()` sets the vendor ID, the product ID and the product version, and
  whether the vendor ID is one of the Bluetooth SIG or of USB. `parse_pnp_id()`
  reads the same from the bytes of another device.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/device_info_service.inc
