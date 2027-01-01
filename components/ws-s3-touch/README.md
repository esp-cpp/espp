# Waveshare ESP32-S3 TouchLCD Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/ws-s3-touch/badge.svg)](https://components.espressif.com/components/espp/ws-s3-touch)

The Waveshare ESP32-S3 TouchLCD is a development board for the ESP32-S3 module.
It features a 1.69-inch 240x280 touchscreen display, a 6-axis IMU (inertial
measurement unit: accelerometer and gyroscope), a buzzer, and a real-time clock
(RTC).

The `espp::WsS3Touch` component is a board support package (BSP) for it: a
singleton, accessed with `espp::WsS3Touch::get()`, which knows the pins of the
board and initializes its parts. There are two versions of the board with
different pins: select yours in menuconfig, under "Waveshare ESP32-S3 TouchLCD
Configuration" (the new one is the default).

## Features

- Display: `initialize_lcd()` sets up the SPI bus, the ST7789 display driver and
  the backlight, `initialize_display()` sets up LVGL. `brightness()` sets the
  backlight in percent, `write_lcd_frame()` and `write_lcd_lines()` draw without
  LVGL.
- Touch (CST816): `initialize_touch()` takes a callback for new touch data,
  `touchpad_data()` returns the latest, and `touchpad_convert()` converts it to
  the coordinates of the rotated display. `initialize_display()` also registers
  the touchpad with LVGL as an input device.
- Buzzer: `initialize_buzzer()`, then `buzzer()` with a duty cycle in percent
  and a frequency; a duty cycle of 0 stops it.
- IMU (QMI8658): `initialize_imu()` takes an optional filter function for the
  orientation, and the ranges and rates. `imu()` returns the driver.
- RTC (PCF85063): `initialize_rtc()`; `rtc()` returns the driver, to set and get
  the time.
- Button (the boot button): `initialize_button()` takes a callback for press and
  release, `button_state()` reads the button.
- `enable()` and `disable()` switch the power of the system; the constructor
  calls `enable()`.
- `internal_i2c()` is the I2C bus of touchscreen, IMU and RTC, `interrupts()`
  the `espp::Interrupt` object of button and touch.

## Usage

```cpp
#include "ws-s3-touch.hpp"

using Bsp = espp::WsS3Touch;
auto &bsp = Bsp::get();

// initialize the LCD, then LVGL with a drawing buffer which is 50 lines high
constexpr size_t pixel_buffer_size = Bsp::lcd_width() * 50;
if (!bsp.initialize_lcd() || !bsp.initialize_display(pixel_buffer_size)) {
  fmt::print("Failed to initialize the display!\n");
  return;
}
// set the display brightness to be 75%
bsp.brightness(75.0f);

if (!bsp.initialize_buzzer() || !bsp.initialize_rtc() ||
    !bsp.initialize_imu()) {
  fmt::print("Failed to initialize the buzzer, the RTC or the IMU!\n");
  return;
}

// beep (50% duty cycle, 1 kHz) while the screen is touched
bsp.initialize_touch([](const auto &data) {
  auto touch = Bsp::get().touchpad_convert(data);
  Bsp::get().buzzer(touch.num_touch_points > 0 ? 50.0f : 0.0f, 1000);
});

// read the time and the acceleration (in g)
std::error_code ec;
auto time = bsp.rtc()->get_time(ec);
if (ec) {
  fmt::print("The clock is not set: {}\n", ec.message());
} else {
  fmt::print("It is {:02d}:{:02d}\n", time.tm_hour, time.tm_min);
}
constexpr float dt = 0.01f; // the time step in s, for an orientation filter
if (bsp.imu()->update(dt, ec)) {
  auto accel = bsp.imu()->get_accelerometer();
  fmt::print("Acceleration: {:.2f} {:.2f} {:.2f}\n", accel.x, accel.y, accel.z);
}
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, or nothing is drawn. The example does this
in a task. It also guards LVGL with a mutex, because the callbacks run in
another task, that of the interrupts. The IMU only has new values after
`imu()->update()`, so call that regularly as well.

## Example

The [example](./example) shows how to use the `espp::WsS3Touch` hardware
abstraction component to initialize the components on the Waveshare ESP32-S3
TouchLCD board.
