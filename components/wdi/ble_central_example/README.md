# WDI BLE Central Example

This example is a WDI (Wheelchair Digital Interface) **host** over Bluetooth LE: it takes
the place of the wheelchair, and connects to an accessory. It uses `espp::WdiBleCentral`.

It scans for the WDI service and connects, again and again until it finds one, and logs
the Control reports that it receives. It reports a made-up state of the chair, and runs
the keepalive watchdog. If the accessory goes quiet it logs `DRIVE DISABLE`, where a real
chair has to stop.

> **Safety:** this is for development, with an emulated wheelchair. Do not let it
> move a real chair without the guidance of the chair's manufacturer.

## How to use example

### Hardware Required

An ESP32-S3 board, and a WDI accessory: a second ESP32-S3 with the
[ble_example](https://github.com/esp-cpp/espp/tree/main/components/wdi/ble_example).

### Build and Flash

Build the project and flash it to the board, then run the monitor to see its output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)
