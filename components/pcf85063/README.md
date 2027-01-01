# PCF85063 Real-Time Clock (RTC) Component

[![Badge](https://components.espressif.com/components/espp/pcf85063/badge.svg)](https://components.espressif.com/components/espp/pcf85063)

The PCF85063 is a real-time clock (RTC) and calendar chip with an I2C interface,
optimized for low power consumption. The `Pcf85063` component configures and
reads its time, sets its alarms, and uses its timer and its clock output. It
talks to the chip through the `write` and `read` functions in its `Config`, so
it is not tied to one I2C driver.

## Features

* Set and read the date and time as the standard `std::tm`: `set_time()` and
  `get_time()`
* `get_time()` sets the error code if the chip says that its oscillator has
  stopped, as the time may then be wrong
* Alarm on the minute, hour, day and weekday, each of which can be enabled or
  disabled: `set_minute_alarm()`, `set_hour_alarm()`, `set_day_alarm()`,
  `set_weekday_alarm()`
* Poll and clear the alarm: `is_alarm_triggered()`, `clear_alarm()`
* Timer, with a flag and a signal at the INT pin: `set_timer_clock()`,
  `set_timer_value()`, `enable_timer()`, `enable_timer_interrupt()`,
  `is_timer_expired()`, `clear_timer_flag()`
* Clock output from 1 Hz to 32.768 kHz, or none: `set_clock_out_frequency()`

## Usage

```cpp
#include "i2c.hpp"
#include "pcf85063.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9,
               .sda_pullup_en = GPIO_PULLUP_ENABLE,
               .scl_pullup_en = GPIO_PULLUP_ENABLE});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Pcf85063::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

espp::Pcf85063 rtc({.write = espp::make_i2c_addressed_write(device),
                    .read = espp::make_i2c_addressed_read(device)});

// set the time to 2023-01-01 00:00:00, which was a Sunday
std::tm time{};
time.tm_year = 2023 - 1900;
time.tm_mon = 0; // January
time.tm_mday = 1;
time.tm_wday = 0; // Sunday
rtc.set_time(time, ec);

// and read it back
time = rtc.get_time(ec);
if (!ec) {
  fmt::print("The time is {:%Y-%m-%d %H:%M:%S}\n", time);
}
```

`set_time()` stores the weekday that is in `tm_wday`, and does not work it out
from the date. Only the last two digits of the year are stored, and `get_time()`
returns a year from 2000 to 2099.

## Example

The [example](./example) shows how to use the `espp::Pcf85063` component to
initialize and communicate with the PCF85063 RTC.
