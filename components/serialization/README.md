# Serialization Component

[![Badge](https://components.espressif.com/components/espp/serialization/badge.svg)](https://components.espressif.com/components/espp/serialization)

The serialization library is a light wrapper around the third-party
[alpaca](https://github.com/p-ranav/alpaca) serialization library, providing
boilerplate-free binary (de-)serialization of arbitrary objects. A `struct` is
turned into bytes, to store or send it, and back, without a list of its members
or any code for each type.

The `Serialization` component provides a simple wrapper with reasonable default
options around `alpaca`. The default serialization/deserialization options are
configured such that messages / types can be distinguished from each other.

## Features

- `espp::serialize()` writes an object into a C array, a `std::array` or a
  `std::vector`, and returns the number of bytes.
- `espp::deserialize()` returns the object, and sets a `std::error_code` if the
  bytes do not fit the type. It can be given the number of bytes, if the buffer
  is larger than the message.
- Members can be numbers, strings, vectors, bitsets and other types that
  `alpaca` supports.
- The default options (`espp::SERIALIZATION_DEFAULT_OPTIONS`) are
  `fixed_length_encoding` and `with_version`. The version is a hash of the type,
  which is put before the data and checked when it is read.
- Other `alpaca::options`, such as `big_endian` or `with_checksum`, can be given
  as a template parameter.

## Usage

```cpp
#include <string>
#include <system_error>
#include <vector>

#include "format.hpp"
#include "serialization.hpp"

struct Message {
  uint8_t id;
  std::vector<uint32_t> data;
  std::string name;
};

Message message{42, {1, 3, 3, 7}, "the meaning of life"};

std::vector<uint8_t> buffer;
auto num_bytes = espp::serialize(message, buffer);
fmt::print("serialized {} bytes\n", num_bytes);

std::error_code ec;
auto copy = espp::deserialize<Message>(buffer, ec);
if (ec) {
  fmt::print("could not deserialize: {}\n", ec.message());
} else {
  fmt::print("id: {}, data: {}, name: {}\n", copy.id, copy.data, copy.name);
}
```

Use types with a fixed size, such as `uint8_t` or `int32_t`, for the members,
not `int` or `size_t`. Both sides have to use the same options.

## Example

The [example](./example) shows the use of the `serialization` component (and the
`alpaca` library it wraps) to perform robust and reliable binary serialization
and deserialization of arbitrary objects.
