# Format Component

[![Badge](https://components.espressif.com/components/espp/format/badge.svg)](https://components.espressif.com/components/espp/format)

Format is a simple component which exposes `libfmt`
([fmtlib/fmt](https://github.com/fmtlib/fmt)) for use within esp-idf as a single
include. `format.hpp` includes the parts of the library for formatting and
printing, colors, `std::chrono`, containers, streams and the types of the
standard library, all of them header-only. The other espp components use it for
their log output, and many of them have a `*_formatters.hpp` that makes their
types printable too.

## Features

- `fmt::format()` returns a `std::string`, `fmt::print()` prints to the console.
- `fmt::print()` with a style, such as `fmt::fg(fmt::terminal_color::green)`,
  prints in color.
- Durations and time points, containers such as `std::vector`, and types such as
  `std::optional`, `std::bitset` and `std::filesystem::path` can be printed as
  they are.
- A type of your own can be printed once `fmt::formatter` is specialized for it.
  A container of that type can then be printed as well.

## Usage

```cpp
#include <chrono>
#include <string>
#include <vector>

#include "format.hpp"

struct Reading {
  int channel;
  float volts;
};

// tells libfmt how to print a Reading
template <> struct fmt::formatter<Reading> {
  template <typename ParseContext> constexpr auto parse(ParseContext &ctx) const {
    return ctx.begin();
  }

  template <typename FormatContext>
  auto format(const Reading &reading, FormatContext &ctx) const {
    return fmt::format_to(ctx.out(), "ch{}: {:.2f} V", reading.channel, reading.volts);
  }
};

void print_readings() {
  std::vector<Reading> readings = {{0, 1.25f}, {1, 3.3f}};
  fmt::print("{}\n", readings[0]);
  fmt::print(fmt::fg(fmt::terminal_color::green), "all: {}\n", readings);

  std::string text = fmt::format("{:#06x} after {:%H:%M:%S}", 255, std::chrono::seconds(3725));
  fmt::print("{}\n", text); // 0x00ff after 01:02:05
}
```

The specialization has to be outside of any function or class.
