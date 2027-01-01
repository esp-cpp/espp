# Base Peripheral

[![Badge](https://components.espressif.com/components/espp/base_peripheral/badge.svg)](https://components.espressif.com/components/espp/base_peripheral)

The `espp::BasePeripheral` class is a base class for all peripherals. It
provides a common interface for all peripherals and is used to access the
peripheral's registers. It is primarily designed to be used as a base class for
peripheral classes that communicate using I2C (address-based) or SPI/SSI
(CS-based) protocols.

The base class provides an interface for specifying different communications
functions that the peripheral may use, as well as providing some base
implementations for common functionality such as reading / writing u8 and u16
values from / to a register. The functions are in its `Config`, so a driver that
derives from it is not tied to one bus driver.

## Features

- Template parameters for the type of the register address, whether the bus has
  device addresses, and the byte order of register addresses and of data.
- A `Config` with `probe`, `write`, `read`, `read_register` and
  `write_then_read`. Only the ones the driver uses are needed: without
  `read_register`, registers are read with `write_then_read`, or else with
  `write` and then `read`.
- `read_u8_from_register()`, `read_u16_from_register()`,
  `read_many_from_register()`, and `write_u8_to_register()`,
  `write_u16_to_register()` and `write_many_to_register()`.
- `set_bits_in_register()`, `clear_bits_in_register()`,
  `toggle_bits_in_register()` and `set_bits_in_register_by_mask()` read a
  register, change it and write it back.
- `read_u8()`, `write_u8()`, `write_then_read()` and others for devices without
  registers.
- Errors are returned in a `std::error_code`: `io_error` if a bus function
  returned false, `operation_not_supported` if it was not set.
- A recursive mutex, so that only one operation runs at a time.
- It is a `BaseComponent`, so it has a logger.

## Usage

```cpp
#include <system_error>

#include "base_peripheral.hpp"
#include "i2c.hpp"

// a driver for a device with an address and 8 bit register addresses
class MyDevice : public espp::BasePeripheral<> {
public:
  explicit MyDevice(const Config &config)
      : BasePeripheral(config, "MyDevice") {}

  void enable(std::error_code &ec) { set_bits_in_register(CONTROL, 0x01, ec); }
  uint16_t value(std::error_code &ec) const { return read_u16_from_register(VALUE, ec); }

protected:
  enum Register : uint8_t { CONTROL = 0x00, VALUE = 0x02 };
};

espp::I2c i2c({.port = I2C_NUM_0, .sda_io_num = GPIO_NUM_8, .scl_io_num = GPIO_NUM_9});
std::error_code ec;
auto i2c_device = i2c.add_device<uint8_t>({.device_address = 0x42}, ec);

MyDevice device({
    .address = 0x42,
    .write = espp::make_i2c_addressed_write(i2c_device),
    .write_then_read = espp::make_i2c_addressed_write_then_read(i2c_device),
});
device.enable(ec);
uint16_t value = ec ? 0 : device.value(ec);
fmt::print("value: {}, error: {}\n", value, ec.message());
```

The read and write functions are protected: the driver uses them, and has its
own public functions. `probe()`, `set_address()` and `set_config()` are public.
`MyDevice` and its registers are made up; `Bm8563` and `Tt21100` are two of the
real drivers in espp.
