# Display Drivers Components

[![Badge](https://components.espressif.com/components/espp/display_drivers/badge.svg)](https://components.espressif.com/components/espp/display_drivers)

This component contains a set of reusable display-controller implementations
designed to be used with the `display` component, which connects them to LVGL.

The drivers follow the shared object-style `display_drivers::Controller` /
`display_drivers::MipiDbiDisplayDriver` architecture, with controller state
owned per instance instead of hidden behind static globals. They are not tied to
one bus: a driver sends through a `display_drivers::PanelIo` object, or through
functions you provide.

It also contains the `SpiPanelIo` transport helper in `include/spi_panel_io.hpp`
(also aliased as `SpiCommandData`) for SPI-connected command/data panels built
on top of the shared `spi` component.

## Features

- All drivers have the same functions: `initialize()` resets and configures the
  controller, `set_rotation()` rotates the image, and `set_offset()` moves it.
- `flush()` is for LVGL's flush callback. `fill()` and `clear()` draw a
  rectangle without LVGL, and `write_lines()` sends pixels which are already in
  the format of the panel.
- `display_drivers::Config` has the reset and data/command pins, and the
  settings which differ from panel to panel: inverted colors, color order,
  mirroring and offsets.
- `Sh8601` and `Ssd1351`, which are for OLED displays, also have
  `set_brightness()` and `get_brightness()`.
- `SpiPanelIo` queues commands and pixels, calls a function of yours from the
  interrupt when the pixels have been sent, and waits for what is queued with
  `wait()`.
- For other connections, such as MIPI-DSI or quad SPI, set the function
  `write_command` of the config (and `lcd_send_lines` for the pixels) in place
  of `panel_io`.

## Included Drivers

- `Ek79007` (MIPI-DSI)
- `Gc9a01`
- `Ili9341`
- `Ili9881` (MIPI-DSI)
- `Jd9365` (MIPI-DSI)
- `Sh8601`
- `Ssd1351`
- `St7121` (MIPI-DSI)
- `St7123` (MIPI-DSI)
- `St7789`
- `St7796`

## Usage

```cpp
#include <atomic>

#include "display.hpp"
#include "spi.hpp"
#include "st7789.hpp"

using Display = espp::Display<lv_color16_t>;
constexpr size_t buffer_pixels = 320 * 50;
static std::atomic<lv_display_t *> flushing{nullptr};

// the SPI bus and the panel on it, here with the pins of the ESP32-S3-BOX
static espp::Spi spi(espp::Spi::Config{
    .sclk_io_num = GPIO_NUM_7, .mosi_io_num = GPIO_NUM_6,
    .max_transfer_sz = buffer_pixels * sizeof(lv_color16_t)});
static espp::SpiPanelIo panel_io(espp::SpiPanelIo::Config{
    .spi = &spi,
    .device_config = {.clock_speed_hz = 60 * 1000 * 1000,
                      .cs_io_num = GPIO_NUM_5,
                      .queue_size = 6},
    .data_command_io = GPIO_NUM_4,
    .post_transaction_callback_bit_mask =
        1u << static_cast<uint32_t>(espp::display_drivers::Flags::FLUSH_BIT),
    // the pixels have been sent: LVGL may use their buffer again
    .post_transaction_callback =
        [](uint32_t) { lv_display_flush_ready(flushing.load()); }});

static espp::St7789 driver(espp::display_drivers::Config{
    .panel_io = &panel_io,
    .write_command = nullptr, .lcd_send_lines = nullptr,
    .reset_pin = GPIO_NUM_48, .data_command_pin = GPIO_NUM_4,
    .invert_colors = true, .swap_color_order = true,
    .mirror_x = true, .mirror_y = true});
if (!panel_io.initialized()) {
  fmt::print("Could not add the display to the SPI bus\n");
  return;
}
driver.initialize();

static Display display(
    Display::LvglConfig{
        .width = 320, .height = 240,
        .flush_callback =
            [](lv_display_t *disp, const lv_area_t *area, uint8_t *pixels) {
              flushing = disp;
              driver.flush(disp, area, pixels);
            },
        .rotation_callback =
            [](const auto &rotation) { driver.set_rotation(rotation); }},
    Display::LcdConfig{.backlight_pin = GPIO_NUM_45},
    Display::DynamicMemoryConfig{.pixel_buffer_size = buffer_pixels});
```

Nothing is drawn until the application calls `lv_task_handler()`, which it has
to do regularly; the example does so in a task. `SpiPanelIo` calls
`post_transaction_callback` from an interrupt: the example therefore keeps that
function in IRAM.

## Example

The [example](./example) is designed to show how the `display_drivers` component
can be used to drive various different displays with LVGL and a simple GUI (that
is contained within the example: `main/gui.hpp`).
