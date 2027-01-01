# Codec (Audio) Component

[![Badge](https://components.espressif.com/components/espp/codec/badge.svg)](https://components.espressif.com/components/espp/codec)

The `codec` component contains a couple audio codec components copied and
modified from [esp-adf](https://github.com/espressif/esp-adf), specifically from
the
[esp_codec_dev](https://github.com/espressif/esp-adf/tree/master/components/esp_codec_dev)
component. A codec is the chip between the I2S audio bus and a speaker or
microphone. These drivers configure the chip through its registers; the audio
data itself goes over I2S, which they do not set up.

It supports the following components:

- es7210 microphone input
- es8311 audio output, and microphone input
- es8388 audio output; the driver has functions for its inputs too

These components needed to be modified to better support defining custom `write`
and `read` functions, to better make use of `espp::I2c` and functional
interfaces.

To play or record audio, rather use the `audio` component: its `espp::Audio`
sets up I2S and the codec, and its adapters `espp::Es7210Codec`,
`espp::Es8311Codec` and `espp::Es8388Codec` are built on these drivers. The BSPs
(board support packages) such as `esp-box` and `m5stack-tab5` do so.

## Features

- Each driver gets its bus through two functions, e.g. `set_es8311_write()` and
  `set_es8311_read()`.
- ES8311 (`es8311.hpp`): `es8311_codec_init()`, `es8311_codec_config_i2s()` and
  `es8311_codec_ctrl_state()` configure and start it.
  `es8311_codec_set_voice_volume()` sets the volume (0 - 100),
  `es8311_set_voice_mute()` mutes (set the volume again after unmuting), and
  `es8311_codec_set_sample_rate()` changes the sample rate.
  `es8311_set_mic_gain()` sets the gain for recording.
- ES8388 (`es8388.hpp`): `es8388_init()`, `es8388_config_i2s()` and
  `es8388_ctrl_state()`, `es8388_set_voice_volume()` and
  `es8388_set_voice_mute()`. `es8388_config_dac_output()` and
  `es8388_config_adc_input()` select the outputs and inputs.
- ES7210 (`es7210.hpp`): `es7210_adc_init()`, `es7210_adc_config_i2s()` and
  `es7210_adc_ctrl_state()`. `es7210_mic_select()` selects from its four
  microphone inputs, and `es7210_adc_set_gain()` and `es7210_adc_set_gain_all()`
  set their gain.
- `i2s_tx_feed.hpp` is for a task which plays audio from a FreeRTOS stream
  buffer. `espp::i2s_tx_feed::Feeder::fill_block()` fills each block with audio,
  and with silence when there is none, so that the I2S buffers never run empty,
  which would be heard as a pop.

## Usage

```cpp
#include "es8311.hpp"
#include "i2c.hpp"

// the I2C bus of the codec, here with the pins of the ESP32-S3-BOX
static espp::I2c i2c(espp::I2c::Config{.sda_io_num = GPIO_NUM_8,
                                       .scl_io_num = GPIO_NUM_18,
                                       .sda_pullup_en = GPIO_PULLUP_ENABLE,
                                       .scl_pullup_en = GPIO_PULLUP_ENABLE});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = 0x18}, ec);
if (!device) {
  fmt::print("Could not add the ES8311: {}\n", ec.message());
  return;
}
// how the driver writes and reads the registers of the chip
set_es8311_write(espp::make_i2c_addressed_write(device));
set_es8311_read(espp::make_i2c_addressed_read_register(device));

// play 16 bit audio at 48 kHz; the ESP32 generates the I2S clocks
audio_hal_codec_config_t config{};
config.codec_mode = AUDIO_HAL_CODEC_MODE_DECODE;
config.dac_output = AUDIO_HAL_DAC_OUTPUT_ALL;
config.i2s_iface.mode = AUDIO_HAL_MODE_SLAVE;
config.i2s_iface.fmt = AUDIO_HAL_I2S_NORMAL;
config.i2s_iface.samples = AUDIO_HAL_48K_SAMPLES;
config.i2s_iface.bits = AUDIO_HAL_BIT_LENGTH_16BITS;
if (es8311_codec_init(&config) != ESP_OK ||
    es8311_codec_config_i2s(config.codec_mode, &config.i2s_iface) != ESP_OK ||
    es8311_codec_ctrl_state(config.codec_mode, AUDIO_HAL_CTRL_START) !=
        ESP_OK) {
  fmt::print("Could not start the ES8311\n");
  return;
}
es8311_codec_set_voice_volume(60); // percent
```

The drivers for the ES8311 and the ES7210 expect a master clock (MCLK) of 256
times the sample rate. The `write` and `read` functions are kept in global
variables, so there can be one chip of each type. An amplifier behind the codec,
and the pin which turns it on, are up to the application.
