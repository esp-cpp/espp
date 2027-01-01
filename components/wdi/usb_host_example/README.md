# WDI USB Host Example

This example is a WDI (Wheelchair Digital Interface) **host** over USB: it takes the
place of the wheelchair, and an accessory is plugged into it. It uses `espp::WdiUsbHost`.

It logs the Control reports that it receives, reports a made-up state of the chair, and
runs the keepalive watchdog. If the accessory goes quiet it logs `DRIVE DISABLE`, where a
real chair has to stop.

> **Safety:** this is for development, with an emulated wheelchair. Do not let it
> move a real chair without the guidance of the chair's manufacturer.

## How to use example

### Hardware Required

An ESP32-S3 board with its native USB port as the host, and a WDI accessory on it: a
second ESP32-S3 with the [usb_example](https://github.com/esp-cpp/espp/tree/main/components/wdi/usb_example). The port has to supply the
accessory with 5 V (VBUS), or a self-powered hub between the two has to.

The native USB port is taken by the host, so the log goes to UART0. Use a board with a
USB-to-UART bridge, or an adapter, to see it.

### Build and Flash

Build the project and flash it to the board, then run the monitor to see its output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)
