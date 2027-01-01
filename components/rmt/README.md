# RMT (Remote Control Transceiver) Component

[![Badge](https://components.espressif.com/components/espp/rmt/badge.svg)](https://components.espressif.com/components/espp/rmt)

The `Rmt` class provides a wrapper around the ESP32 RMT peripheral, which sends
precisely timed pulses on a pin. It allows you to send infrared signals with the
ESP32, or to drive LEDs such as the WS2812. See the [esp-idf
documentation](https://docs.espressif.com/projects/esp-idf/en/latest/api-reference/peripherals/rmt.html)
for more information about the RMT peripheral.

The `RmtEncoder` class provides a wrapper around the ESP32 [rmt
encoder](https://docs.espressif.com/projects/esp-idf/en/latest/api-reference/peripherals/rmt.html#rmt-encoder)
functionality. An encoder turns your data into pulses while it is sent.

The main functionality of the `Rmt` / `RmtEncoder` classes beyond what is
provided by the esp-idf is to allow the use of the RMT peripheral with c++
functions (such as with bound functions, functionals, etc.). It also provides a
simpler wrapper / interface to the user.

## Features

- `transmit()` sends a buffer and waits until it has been sent, so the buffer
  can be reused or freed at once.
- `set_encoder()` sets the encoder, which the `Rmt` object then owns.
- Both can be called from several threads.
- The functions of an encoder (`encode`, `del` and `reset` in its `Config`) are
  `std::function`s, for example lambdas.
- Ready-made pulse timings for WS2812 and SK6805 LEDs, for a resolution of 10
  MHz: `ws2812_10mhz_bytes_encoder_config` and
  `sk6805_10mhz_bytes_encoder_config`.
- The clock source, the resolution and the use of DMA can be configured.

Only sending is supported, not receiving.

## Usage

```cpp
#include <memory>

#include "rmt.hpp"

// an encoder which turns each byte into 8 pulses, with the timing of a WS2812
auto encoder = std::make_unique<espp::RmtEncoder>(espp::RmtEncoder::Config{
    .bytes_encoder_config = espp::RmtEncoder::ws2812_10mhz_bytes_encoder_config,
    .encode = [](auto channel, auto *copy_encoder, auto *bytes_encoder, const void *data,
                 size_t data_size, rmt_encode_state_t *ret_state) -> size_t {
      return bytes_encoder->encode(bytes_encoder, channel, data, data_size, ret_state);
    },
    .del = [](auto *) -> esp_err_t { return ESP_OK; },
    .reset = [](auto *) -> esp_err_t { return ESP_OK; },
});

espp::Rmt rmt(espp::Rmt::Config{
    .gpio_num = 18,              // data pin of the LED
    .resolution_hz = 10'000'000, // has to match the timing of the encoder
});
rmt.set_encoder(std::move(encoder));

// the color of one LED: green, red, blue
const uint8_t data[3] = {0, 32, 0};
if (!rmt.transmit(data, sizeof(data))) {
  fmt::print("Failed to transmit\n");
}
```

The encoder functions are also called from the interrupt of the RMT driver,
while the data is being sent. The encoder of the example sends the reset code of
the LED after the data, too. To drive LEDs, the `neopixel` component does all
this for you.

## Example

The [example](./example) shows the use of the `espp::Rmt` and `espp::RmtEncoder`
classes of the `rmt` component for driving an LED.
