# St25dv I2C Dynamic Near Field Communications (NFC) Tag Component

[![Badge](https://components.espressif.com/components/espp/st25dv/badge.svg)](https://components.espressif.com/components/espp/st25dv)

The `St25dv` provides a utility class for NFC using the ST25DV Dynamic NFC /
RFID tag. The tag includes 4Kb, 16Kb, or 64Kb EEPROM along with support for fast
transfer mode - which enables bi-directional communications with other NFC/RFID
enabled devices such as phones. This chip stores in its EEPROM NFC T5T tag
records - which include a CC header (that this class maintains) followed by
serialized NDEF records.

The ESP is connected to the tag over I2C. The component uses the `write` and
`read` functions in its `Config`, so it is not tied to one I2C driver. They get
the I2C address as their first parameter: the tag has one address for its data
(`DATA_ADDRESS`) and another for its configuration (`SYST_ADDRESS`).

## Features

* Write one or more NDEF records of the [ndef component](../ndef), with the
  headers that they need: `set_record()`, `set_records()`
* Read and write the bytes of the EEPROM: `read()`, `write()`
* `get_interrupt_status()` says what happened on the radio side since the last
  call, such as a field that appeared or went away, or a write to the EEPROM
* Fast transfer mode for messages of up to 255 bytes through the tag's mailbox:
  `start_fast_transfer_mode()`, `transfer()`, `get_ftm_length()`, `receive()`,
  `stop_fast_transfer_mode()`

## Usage

```cpp
#include "i2c.hpp"
#include "st25dv.hpp"

// make the I2C bus that the tag is on
espp::I2c i2c({.port = I2C_NUM_0, .sda_io_num = GPIO_NUM_8, .scl_io_num = GPIO_NUM_9});
std::error_code ec;
// the tag has two I2C addresses, so make a device for each
auto data_device = i2c.add_device<uint8_t>({.device_address = espp::St25dv::DATA_ADDRESS}, ec);
auto syst_device = i2c.add_device<uint8_t>({.device_address = espp::St25dv::SYST_ADDRESS}, ec);
if (!data_device || !syst_device) {
  fmt::print("Could not add the I2C devices: {}\n", ec.message());
  return;
}

auto write = [=](uint8_t address, const uint8_t *data, size_t length) {
  std::error_code write_ec;
  auto device = address == espp::St25dv::SYST_ADDRESS ? syst_device : data_device;
  return device->write(data, length, write_ec);
};
auto read = [=](uint8_t address, uint8_t *data, size_t length) {
  std::error_code read_ec;
  auto device = address == espp::St25dv::SYST_ADDRESS ? syst_device : data_device;
  return device->read(data, length, read_ec);
};
espp::St25dv st25dv({.write = write, .read = read});

// write a text and a link to the tag, for a phone to read
std::vector<espp::Ndef> records;
records.push_back(espp::Ndef::make_text("hello!"));
records.push_back(espp::Ndef::make_uri("github.com/esp-cpp/espp", espp::Ndef::Uic::HTTPS));
st25dv.set_records(records, ec);
```

`set_record()` and `set_records()` write the 4-byte CC header of tags with less
than 16 Kbit, for 512 bytes of NDEF data; they do not support the 8-byte header
of larger tags yet. Call `stop_fast_transfer_mode()` before you use any of the
other functions again.

## Example

The [example](./example) shows how to configure a `espp::St25dv` class to
communicate with an ST25DV reprogrammable NFC tag.
