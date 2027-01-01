# Utilities Component

[![Badge](https://components.espressif.com/components/espp/utils/badge.svg)](https://components.espressif.com/components/espp/utils)

The `utils` component provides some small, independent utilities which can help
reduce boilerplate code and provide functionality not present in std c++. It is
two headers without any source files, and other espp components use them.

## Features

`bitmask_operators.hpp` lets the values of an `enum class` be used as flags,
once `enable_bitmask_operators` is specialized for that enum:

- `|` and `^` combine two values into a value of the same enum.
- `&` returns a `bool`: whether the two values have at least one bit in common.
- `enum_has_flag()` returns whether all the bits of a flag are set.

`espp_chrono.hpp` converts between numbers and binary-coded decimal (BCD), which
has one decimal digit in each four bits, as real-time clock chips store the
time:

- `espp::decimal_to_bcd()` and `espp::bcd_to_decimal()`

## Usage

```cpp
#include <cstdint>

#include "bitmask_operators.hpp"
#include "espp_chrono.hpp"

enum class Feature : uint8_t { NONE = 0, WIFI = 1, BLE = 2, USB = 4 };

// only enums with this specialization get the operators
template <> struct enable_bitmask_operators<Feature> {
  static constexpr bool enable = true;
};

static constexpr Feature WIRELESS = Feature::WIFI | Feature::BLE;

// has at least one of the two
bool has_radio(Feature features) { return features & WIRELESS; }

// has both of them
bool has_both_radios(Feature features) { return enum_has_flag(features, WIRELESS); }

// 42 seconds are stored as 0x42 in a clock chip
uint8_t seconds_to_register(uint8_t seconds) { return espp::decimal_to_bcd(seconds); }
uint8_t register_to_seconds(uint8_t value) { return espp::bcd_to_decimal(value); }
```

The specialization has to be outside of any function, class or namespace, since
`enable_bitmask_operators` is in the global namespace.
