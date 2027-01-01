# WDI BLE Peripheral Example

This example is a WDI (Wheelchair Digital Interface) **device** over Bluetooth LE: an
accessory such as an alternative joystick, which a wheelchair connects to. It uses
`espp::WdiBlePeripheral` on an `espp::BleGattServer`.

It advertises the WDI service as `espp WDI`, sends a Control report 20 times a second,
asks for Feedback once a second, and logs the Feedback and the host's id.

The joystick goes round in a slow circle. `DriveEnable` is never set, so a chair that
follows the specification does not move. Only set it from a deliberate action of the
user, on a chair that you control.

## How to use example

### Hardware Required

An ESP32-S3 board, and a WDI host to connect to it: a second ESP32-S3 with the
[ble_central_example](https://github.com/esp-cpp/espp/tree/main/components/wdi/ble_central_example).

### Build and Flash

Build the project and flash it to the board, then run the monitor to see its output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)
