# BM8563 Real-Time Clock (RTC) Component

[![Badge](https://components.espressif.com/components/espp/bm8563/badge.svg)](https://components.espressif.com/components/espp/bm8563)

The BM8563 is a battery-backed real-time clock (RTC) chip with an I2C interface.
The `Bm8563` component sets and reads its date and time. It talks to the chip
through the `write` and `write_then_read` functions in its `Config`, so it is
not tied to one I2C driver.

## Features

* Set and read the date and time as the standard `std::tm`: `set_time()` and
  `get_time()`, the same functions as those of the other RTC components
* Set and read them as the structures of this component, `DateTime`, `Date` and
  `Time`: `set_date_time()` and `get_date_time()`, or only one of the two with
  `set_date()`, `get_date()`, `set_time_device()` and `get_time_device()`
* `set_time()` checks the values, and takes the years 1900 to 2099
* `Date`, `Time` and `DateTime` can be compared, and printed with libfmt

## Usage

```cpp
#include "bm8563.hpp"
#include "i2c.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9,
               .sda_pullup_en = GPIO_PULLUP_ENABLE,
               .scl_pullup_en = GPIO_PULLUP_ENABLE});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Bm8563::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

espp::Bm8563 rtc({.write = espp::make_i2c_addressed_write(device),
                  .write_then_read = espp::make_i2c_addressed_write_then_read(device)});

// set the date and time
espp::Bm8563::DateTime date_time = {
    .date = {.year = 2023, .month = 11, .weekday = 4, .day = 23},
    .time = {.hour = 8, .minute = 15, .second = 30}};
rtc.set_date_time(date_time, ec);

// and read them back
date_time = rtc.get_date_time(ec);
if (!ec) {
  fmt::print("The time is {}\n", date_time);
}
```

Use `set_time()` and `get_time()` with `std::tm` in code that has to work with
other RTC chips as well. The component has no functions for the alarm and the
timer of the chip.

## Example

The [example](./example) shows how to use the BM8563 RTC driver to set and get
the time.
