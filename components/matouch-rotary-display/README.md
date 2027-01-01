# Matouch-Rotary-Display Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/matouch-rotary-display/badge.svg)](https://components.espressif.com/components/espp/matouch-rotary-display)

The MaTouch Rotary Display is a development board for the ESP32-S3 module. It
features a 240x240 touchscreen display, a rotary encoder, a push button behind
the screen, and some expansion headers along with other peripherals like a
micro-SD card.

The `espp::MatouchRotaryDisplay` component is a board support package (BSP) for
it: a singleton, accessed with `espp::MatouchRotaryDisplay::get()`, which knows
the pins of the board and initializes the display, the touchpad, the encoder and
the button. It has no functions for the micro-SD card.

## Features

- Display: `initialize_lcd()` sets up the SPI bus, the GC9A01 display driver and
  the backlight, `initialize_display()` sets up LVGL with two drawing buffers of
  the size you give it (in pixels).
- `brightness()` sets and reads the brightness of the backlight, in percent;
  `rotated_display_width()` and `rotated_display_height()` are the size of the
  display in its current rotation.
- `write_lcd_frame()` and `write_lcd_lines()` draw without LVGL. The first swaps
  the bytes of your RGB565 pixels in place for the panel, the second sends them
  as they are, to the panel's own coordinates (no offset is added). Both may
  return before the transfer is done.
- `frame_buffer0()` and `frame_buffer1()` are two full-frame buffers in external
  RAM for the application's own use.
- Touch (CST816): `initialize_touch()` takes a callback for new touch data,
  `touchpad_data()` returns the latest, and `touchpad_convert()` converts it to
  the coordinates of the rotated display. `initialize_display()` also registers
  the touchpad with LVGL as an input device.
- Encoder: `initialize_encoder()` starts counting, `encoder_value()` returns the
  count, and `encoder()` the `espp::AbiEncoder` object.
- Button (press the screen in): `initialize_button()` takes a callback for press
  and release, `button_state()` reads the button.
- `internal_i2c()` is the I2C bus of the touchscreen, `interrupts()` the
  `espp::Interrupt` object of button and touch.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "matouch-rotary-display.hpp"

using Board = espp::MatouchRotaryDisplay;
auto &board = Board::get();

// initialize the LCD, then LVGL with drawing buffers which are 50 lines high
constexpr size_t pixel_buffer_size = Board::lcd_width() * 50;
if (!board.initialize_lcd() || !board.initialize_display(pixel_buffer_size) ||
    !board.initialize_encoder()) {
  fmt::print("Failed to initialize the display or the encoder!\n");
  return;
}
// set the display brightness to be 75%
board.brightness(75.0f);

board.initialize_button([](const auto &event) {
  fmt::print("Button {}\n", event.active ? "pressed" : "released");
});
board.initialize_touch([](const auto &data) {
  auto touch = Board::get().touchpad_convert(data);
  if (touch.num_touch_points > 0) {
    fmt::print("Touched at {}, {}\n", touch.x, touch.y);
  }
});

// show the count of the encoder
lv_obj_t *label = lv_label_create(lv_screen_active());
while (true) {
  lv_label_set_text_fmt(label, "Encoder: %d", board.encoder_value());
  lv_task_handler();
  std::this_thread::sleep_for(std::chrono::milliseconds(16));
}
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, as the loop above does. The callbacks run in
another task, that of the interrupts: guard LVGL with a mutex if they use it, as
the example does. Initialize the display before the encoder and the button,
which log a warning otherwise.

## Example

The [example](./example) shows how to use the `espp::MatouchRotaryDisplay`
hardware abstraction component to initialize the components on the [MaTouch
Rotary
Display](https://wiki.makerfabs.com/MaTouch_ESP32_S3_Rotary_IPS_Display_1.28_GC9A01.html).
