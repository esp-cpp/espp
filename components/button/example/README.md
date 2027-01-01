# Button Example

This example shows how to use the `espp::Button` class to handle input events
from a physical button connected to an ESP32 GPIO pin.

## How to use example

### Hardware Required

This example is designed to be run on an ESP32 board with two buttons: one on
GPIO0, which is the boot button of most dev boards, and one on GPIO12. Both have to
connect the pin to ground when they are pressed (active low), and need a pull-up
resistor, as the example does not turn on the one in the chip.

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view
serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to build projects.

## Example Output

![CleanShot 2024-03-11 at 12 01 03](https://github.com/esp-cpp/espp/assets/213467/28970b95-0467-4568-bb30-468bf1cf28a0)

