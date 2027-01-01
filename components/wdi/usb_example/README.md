# WDI USB Peripheral Example

This example is a WDI (Wheelchair Digital Interface) **device** over USB: an accessory
such as an alternative joystick, which the wheelchair sees as a HID device. It uses
`espp::WdiUsbPeripheral`.

It sends a Control report 20 times a second, asks for Feedback once a second, and logs
the Feedback and the host's id.

The joystick goes round in a slow circle. `DriveEnable` is never set, so a chair that
follows the specification does not move. Only set it from a deliberate action of the
user, on a chair that you control.

## How to use example

### Hardware Required

An ESP32-S3 board with its native USB port connected to a WDI host: a second ESP32-S3
with the [usb_host_example](https://github.com/esp-cpp/espp/tree/main/components/wdi/usb_host_example).

The native USB port is the HID device here, so the log goes to UART0. Use a board with a
USB-to-UART bridge, or an adapter, to see it.

### Build and Flash

Build the project and flash it to the board, then run the monitor to see its output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)
