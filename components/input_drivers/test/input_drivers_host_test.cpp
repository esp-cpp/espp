// Host tests for espp::TouchpadInput and espp::EncoderInput: what LVGL gets from
// them.
//
//   ./run_host_tests.sh input_drivers

#include <algorithm>

#include <doctest/doctest.h>

#include "encoder_input.hpp"
#include "touchpad_input.hpp"

TEST_CASE("the home button of a touchpad is pressed as long as it is, and not for good") {
  {
    uint8_t touches = 0, home = 0;
    espp::TouchpadInput input(
        {.touchpad_read =
             [&](uint8_t *num_touches, uint16_t *x, uint16_t *y, uint8_t *state) {
               *num_touches = touches;
               *x = 100;
               *y = 20;
               *state = home;
             },
         .swap_xy = false,
         .invert_x = true});
    REQUIRE(fake_lvgl::devices.size() == 2);
    auto *touchpad = input.get_touchpad_input_device();
    auto *button = input.get_home_button_input_device();
    CHECK(touchpad->type == LV_INDEV_TYPE_POINTER);
    for (int i = 0; i < 3; i++) {
      home = 1;
      CHECK(fake_lvgl::read(touchpad).state == LV_INDEV_STATE_RELEASED);
      CHECK(fake_lvgl::read(button).state == LV_INDEV_STATE_PRESSED);
      home = 0;
      touches = 1;
      const auto data = fake_lvgl::read(touchpad);
      CHECK(data.state == LV_INDEV_STATE_PRESSED);
      CHECK(data.point.x == 319 - 100);
      CHECK(data.point.y == 20);
      CHECK(fake_lvgl::read(button).state == LV_INDEV_STATE_RELEASED);
      touches = 0;
    }
  }
  CHECK(fake_lvgl::devices.empty());
}

TEST_CASE("an encoder gives its steps and its button") {
  {
    int steps = 0;
    bool pressed = false;
    espp::EncoderInput input({.read = [&](int *enc_diff, bool *button_pressed) {
      *enc_diff = steps;
      *button_pressed = pressed;
    }});
    auto *encoder = input.get_encoder_input_device();
    auto *button = input.get_button_input_device();
    CHECK(encoder->type == LV_INDEV_TYPE_ENCODER);
    CHECK(button->type == LV_INDEV_TYPE_BUTTON);
    for (int value : {3, 0, -2, 100000, -100000}) {
      steps = value;
      pressed = !pressed;
      const auto state = pressed ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
      const auto data = fake_lvgl::read(encoder);
      CHECK(data.enc_diff == std::clamp(value, -32768, 32767));
      CHECK(data.state == state);
      CHECK(fake_lvgl::read(button).state == state);
    }
  }
  CHECK(fake_lvgl::devices.empty());
}
