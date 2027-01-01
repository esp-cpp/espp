Waveshare ESP32-S3 TouchLCD
***************************

WS-S3-Touch
-----------

The Waveshare ESP32-S3 TouchLCD is a development board for the ESP32-S3 module.
It features a 1.69-inch 240x280 touchscreen display, a 6-axis IMU (inertial
measurement unit: accelerometer and gyroscope), a buzzer, and a real-time clock
(RTC).

The `espp::WsS3Touch` component is a board support package (BSP) for it: a
singleton, accessed with `espp::WsS3Touch::get()`, which knows the pins of the
board and initializes its parts. There are two versions of the board with
different pins: select yours in menuconfig, under "Waveshare ESP32-S3 TouchLCD
Configuration" (the new one is the default).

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

.. ------------------------------- Example -------------------------------------

.. toctree::

   ws_s3_touch_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ws-s3-touch.inc
