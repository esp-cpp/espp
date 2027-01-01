# SPI Component

[![Badge](https://components.espressif.com/components/espp/spi/badge.svg)](https://components.espressif.com/components/espp/spi)

The `Spi` class provides a simple C++ wrapper around the ESP-IDF SPI master
driver. It manages SPI bus initialization, per-device registration, blocking
transfers, queued transactions, and bus acquisition. `Spi` is the bus with its
pins; each chip on it is an `Spi::Device` with its own chip-select pin, clock
speed and SPI mode.

## Features

- `add_device()` attaches a device to the bus and returns it as a shared
  pointer.
- `read()`, `write()` and `transfer()` (both directions at once) are blocking
  and take a `std::span`. A `TransactionConfig` adds a command and an address,
  if the device was configured with `command_bits` or `address_bits`.
- `transmit()` and `polling_transmit()` execute an ESP-IDF `spi_transaction_t`
  of your own.
- `queue_transaction()` and `get_transaction_result()` are for transfers in the
  background.
- `acquire_bus()` reserves the bus for one device, until the `BusLock` which it
  returns is destroyed or released.
- `remove_device()`, and the destructor, wait for the queued transactions first.
- `handle()` is the ESP-IDF handle of a device, for functions which are not
  wrapped.
- Errors are reported through a `std::error_code`.

## Usage

```cpp
#include <array>

#include "spi.hpp"

espp::Spi spi({
    .host = SPI2_HOST,
    .sclk_io_num = GPIO_NUM_36,
    .mosi_io_num = GPIO_NUM_38,
    .miso_io_num = GPIO_NUM_35,
    .max_transfer_sz = 16,
});

std::error_code ec;
auto device = spi.add_device(
    {
        .address_bits = 8,
        .mode = 0,
        .clock_speed_hz = 1 * 1000 * 1000,
        .cs_io_num = GPIO_NUM_37,
        .queue_size = 1,
    },
    ec);
if (!device) {
  fmt::print("Failed to create SPI device: {}\n", ec.message());
  return;
}

// send the address 0x80, then read two bytes
std::array<uint8_t, 2> rx_data{};
if (!device->read(rx_data, {.address = 0x80}, ec)) {
  fmt::print("SPI read failed: {}\n", ec.message());
  return;
}
fmt::print("Read bytes: 0x{:02x} 0x{:02x}\n", rx_data[0], rx_data[1]);
```

The `Spi` object has to live as long as its devices are in use: its destructor
removes them from the bus. Buffers and the `spi_transaction_t` of a queued
transaction have to stay valid until its result was collected.

## Example

The [example](./example) shows how to create an SPI bus, attach a device, and
perform a simple addressed read transaction, with the address phase driven on
MOSI and the response read back on MISO.
