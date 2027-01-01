# GPS Component

[![Badge](https://components.espressif.com/components/espp/gps/badge.svg)](https://components.espressif.com/components/espp/gps)

The `Gps` component provides a driver for UART-attached GNSS receivers which
output standard NMEA-0183 sentences, such as the ATGM336H (found on the
M5Stack Cardputer-Adv LoRa+GPS Cap) and the u-blox MIA-M10Q (found on the
LilyGo T-Deck Plus).

It contains two classes:

- `espp::NmeaParser`: a platform-independent, incremental NMEA-0183 parser
  (RMC / GGA, any talker id) with checksum validation, which maintains a
  `espp::GpsFix` (position, altitude, speed, course, satellites, hdop, UTC
  date/time with unix-timestamp conversion).
- `espp::Gps`: a UART-attached wrapper which reads the NMEA stream in a
  background task and provides the latest fix thread-safely (or via
  callback). It also supports writing raw configuration commands to the
  receiver.

## Features

- `fix()` returns a copy of the latest fix, `has_fix()` tells if it is valid.
- The `on_fix` callback gets the current fix once per update of the receiver.
- The `on_sentence` callback gets each sentence with a valid checksum, for
  logging or to parse types which the component does not know.
- `write()` sends raw commands to the receiver. It needs `tx_io_num`; to only
  receive, `rx_io_num` is enough.
- `start()` and `stop()` install and remove the UART driver and its task. The
  constructor starts it, unless `auto_start` is false.
- `GpsFix::speed_mps()` and `GpsFix::unix_timestamp()` convert the speed and the
  time.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "gps.hpp"

using namespace std::chrono_literals;

espp::Gps gps({
    .uart_port = UART_NUM_1,
    .tx_io_num = GPIO_NUM_17, // to the RX pin of the receiver
    .rx_io_num = GPIO_NUM_16, // to the TX pin of the receiver
    .baud_rate = 9600,
    .on_fix =
        [](const espp::GpsFix &fix) {
          if (fix.valid) {
            fmt::print("{:.6f}, {:.6f}, {:.1f} m, {:02}:{:02}:{:04.1f} UTC\n", fix.latitude,
                       fix.longitude, fix.altitude, fix.hour, fix.minute, fix.second);
          } else {
            fmt::print("Waiting for a fix ({} satellites in use)\n", fix.num_satellites);
          }
        },
});

// or ask for the latest fix when you need it
std::this_thread::sleep_for(10s);
if (gps.has_fix()) {
  fmt::print("The unix time is {}\n", gps.fix().unix_timestamp());
}
```

The callbacks run in the task which reads the UART. `on_fix` is also called
while there is no valid fix, so check `fix.valid`.

## Example

The [example](./example) shows how to use the `espp::Gps` component to parse
GNSS data, configurable (via menuconfig) for the M5Stack Cardputer-Adv
LoRa+GPS Cap, the LilyGo T-Deck Plus, or custom hardware.
