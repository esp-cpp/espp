# ABI Encoder Component

[![Badge](https://components.espressif.com/components/espp/encoder/badge.svg)](https://components.espressif.com/components/espp/encoder)

The `AbiEncoder` is a configurable container wrapping the [pulse
count](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/pcnt.html)
ESP peripheral API as it would be configured for an incremental encoder with
quadrature output (see
[Wikipedia](https://en.wikipedia.org/wiki/Incremental_encoder)). The A and the B
signal of the encoder are connected to two GPIOs. The `AbiEncoder` can be
configured to be either `LINEAR` or `ROTATIONAL`, and provides access to the
current `count` of the encoder (including overflow and underflow).

## Features

* `get_count()` returns the signed count, which goes on beyond the limits of the
  hardware counter (`high_limit` and `low_limit`)
* `EncoderType::ROTATIONAL` also has `get_revolutions()`, `get_radians()` and
  `get_degrees()`, from the `counts_per_revolution` in the `Config`
* `EncoderType::LINEAR` has only the count
* `start()`, `stop()` and `clear()`; a stopped encoder keeps its count
* Glitch filter in the hardware for short pulses: `Config::max_glitch_ns`, where
  0 disables it

## Usage

```cpp
#include <chrono>
#include <thread>

#include "abi_encoder.hpp"

espp::AbiEncoder<espp::EncoderType::ROTATIONAL> encoder({
    .a_gpio = 9,
    .b_gpio = 10,
    .high_limit = 8192,
    .low_limit = -8192,
    .counts_per_revolution = 4096,
});
encoder.start();

while (true) {
  auto count = encoder.get_count();
  auto degrees = encoder.get_degrees();
  fmt::print("count: {}, {:.1f} degrees\n", count, degrees);
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
}
```

The hardware counts on its own, so there is nothing to call regularly, but it
counts only after `start()`. The index signal (I or Z) is not used yet, even if
`i_gpio` is set.

## Example

The [example](./example) shows the use of the `espp::AbiEncoder` from the
`encoder` component. It showcases both the `EncoderType::ROTATIONAL` and
`EncoderType::LINEAR` uses of the `AbiEncoder`.
