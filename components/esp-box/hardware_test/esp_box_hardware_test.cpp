// Hardware tests of espp::EspBox on an ESP32-S3-BOX / BOX-3: its I2C devices,
// the SPI LCD driven through LVGL (flush release, rotation, heap), touch and
// the IMU. Nothing needs to be wired. See test/hardware/README.md
// (BOARD=esp-box-3).
#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include <esp_heap_caps.h>
#include <esp_timer.h>

#include "esp-box.hpp"
// lv_display_t::flushing (display.hpp no longer exposes LVGL's private headers)
#include "src/display/lv_display_private.h"

using namespace std::chrono_literals;

namespace {

espp::EspBox &box() { return espp::EspBox::get(); }

// 50 lines of the 320 px wide panel per display buffer (double buffered)
constexpr size_t kPixelBufferSize = espp::EspBox::lcd_width() * 50;

void look(const char *what) {
  std::printf("  [look] %s\n", what);
  std::fflush(stdout);
}

// The LCD and the LVGL display, initialized once (EspBox is a singleton and
// cannot initialize them twice).
lv_display_t *display() {
  static bool ok = box().initialize_lcd() && box().initialize_display(kPixelBufferSize);
  REQUIRE(ok);
  return box().display()->get_lvgl_display();
}

// Wait until LVGL's last flush of `disp` has been released.
bool wait_flushed(const lv_display_t *disp, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (disp->flushing) {
    if (std::chrono::steady_clock::now() > deadline)
      return false;
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

// Redraw the whole screen of `disp` now and wait for the last flush.
// Returns how long it took, in microseconds (or -1 if the flush never ended).
int64_t refresh(lv_display_t *disp) {
  lv_obj_invalidate(lv_display_get_screen_active(disp));
  const int64_t start = esp_timer_get_time();
  lv_refr_now(disp);
  if (!wait_flushed(disp, 1000ms))
    return -1;
  return esp_timer_get_time() - start;
}

void fill(lv_display_t *disp, lv_color_t color) {
  lv_obj_t *screen = lv_display_get_screen_active(disp);
  lv_obj_clean(screen);
  lv_obj_set_style_bg_color(screen, color, 0);
  lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
}

size_t free_internal() { return heap_caps_get_free_size(MALLOC_CAP_INTERNAL); }

} // namespace

TEST_CASE("the box is detected and the devices on its internal I2C bus answer") {
  const auto type = box().box_type();
  MESSAGE("box type: " << fmt::format("{}", type));
  REQUIRE(type != espp::EspBox::BoxType::UNKNOWN);

  auto &i2c = box().internal_i2c();
  if (type == espp::EspBox::BoxType::BOX3) {
    CHECK((i2c.probe_device(espp::Gt911::DEFAULT_ADDRESS_1) ||
           i2c.probe_device(espp::Gt911::DEFAULT_ADDRESS_2)));
    CHECK(i2c.probe_device(espp::EspBox::Imu::DEFAULT_ADDRESS));
  } else {
    CHECK(i2c.probe_device(espp::Tt21100::DEFAULT_ADDRESS));
  }
  CHECK(i2c.probe_device(0x18));                             // ES8311 codec
  CHECK((i2c.probe_device(0x40) || i2c.probe_device(0x41))); // ES7210 ADC

  // an address nobody answers is refused, and the bus keeps working after it
  CHECK_FALSE(i2c.probe_device(0x7e));
  CHECK(i2c.probe_device(0x18));
}

TEST_CASE("the LCD and the LVGL display initialize once") {
  lv_display_t *disp = display();
  REQUIRE(disp != nullptr);
  CHECK(lv_display_get_horizontal_resolution(disp) == espp::EspBox::lcd_width());
  CHECK(lv_display_get_vertical_resolution(disp) == espp::EspBox::lcd_height());
  // a second LCD initialization is refused; a second display initialization
  // reports success (#998) but keeps the display it has
  CHECK_FALSE(box().initialize_lcd());
  CHECK(box().initialize_display(kPixelBufferSize));
  CHECK(box().display()->get_lvgl_display() == disp);
}

TEST_CASE("a full-screen redraw is flushed completely, in every color") {
  lv_display_t *disp = display();
  const struct {
    lv_color_t color;
    const char *name;
  } steps[] = {{lv_color_make(255, 0, 0), "screen: red"},
               {lv_color_make(0, 255, 0), "screen: green"},
               {lv_color_make(0, 0, 255), "screen: blue"},
               {lv_color_make(255, 255, 255), "screen: white"},
               {lv_color_make(0, 0, 0), "screen: black"}};
  for (const auto &step : steps) {
    fill(disp, step.color);
    look(step.name);
    const int64_t took = refresh(disp);
    CHECK(took > 0);
    MESSAGE(std::string(step.name) << ": redraw took " << took << " us");
    std::this_thread::sleep_for(300ms);
  }
}

TEST_CASE("the box's flush is released even when another LVGL display is the default (#998)") {
  lv_display_t *disp = display();

  // a second (off-screen) display that becomes the default
  static uint8_t other_buf[16 * 16 * 2];
  lv_display_t *other = lv_display_create(16, 16);
  REQUIRE(other != nullptr);
  lv_display_set_buffers(other, other_buf, nullptr, sizeof(other_buf),
                         LV_DISPLAY_RENDER_MODE_PARTIAL);
  lv_display_set_flush_cb(
      other, [](lv_display_t *d, const lv_area_t *, uint8_t *) { lv_display_flush_ready(d); });
  lv_display_set_default(other);
  REQUIRE(lv_display_get_default() == other);

  // before #998 the SPI completion released lv_display_get_default() (the
  // other display): the box's flush never ended and lv_refr_now() hung here
  fill(disp, lv_color_make(0, 80, 0));
  look("screen: dark green (drawn while another display is the default)");
  const int64_t took = refresh(disp);
  CHECK(took > 0);
  CHECK(refresh(other) > -1);

  lv_display_delete(other);
  lv_display_set_default(disp);
  fill(disp, lv_color_make(0, 0, 0));
  CHECK(refresh(disp) > 0);
}

TEST_CASE("each rotation swaps the resolution and redraws the whole screen") {
  lv_display_t *disp = display();
  const struct {
    lv_display_rotation_t rotation;
    const char *name;
  } rotations[] = {
      {LV_DISPLAY_ROTATION_0, "rotation 0: 'TOP LEFT' in the top-left corner, landscape"},
      {LV_DISPLAY_ROTATION_90, "rotation 90: 'TOP LEFT' in the top-left corner, portrait"},
      {LV_DISPLAY_ROTATION_180, "rotation 180: 'TOP LEFT' in the top-left corner, upside down"},
      {LV_DISPLAY_ROTATION_270, "rotation 270: 'TOP LEFT' in the top-left corner, portrait"},
  };
  for (const auto &r : rotations) {
    lv_display_set_rotation(disp, r.rotation);
    const bool portrait =
        r.rotation == LV_DISPLAY_ROTATION_90 || r.rotation == LV_DISPLAY_ROTATION_270;
    const int32_t w = lv_display_get_horizontal_resolution(disp);
    const int32_t h = lv_display_get_vertical_resolution(disp);
    CHECK(w ==
          static_cast<int32_t>(portrait ? espp::EspBox::lcd_height() : espp::EspBox::lcd_width()));
    CHECK(h ==
          static_cast<int32_t>(portrait ? espp::EspBox::lcd_width() : espp::EspBox::lcd_height()));
    CHECK(box().rotated_display_width() == static_cast<size_t>(w));
    CHECK(box().rotated_display_height() == static_cast<size_t>(h));

    fill(disp, lv_color_make(0, 0, 60));
    lv_obj_t *screen = lv_display_get_screen_active(disp);
    lv_obj_t *corner = lv_obj_create(screen);
    lv_obj_set_size(corner, 120, 40);
    lv_obj_align(corner, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_color(corner, lv_color_make(255, 160, 0), 0);
    lv_obj_t *label = lv_label_create(corner);
    lv_label_set_text(label, "TOP LEFT");
    lv_obj_center(label);
    look(r.name);
    CHECK(refresh(disp) > 0);
    std::this_thread::sleep_for(700ms);
  }
  lv_display_set_rotation(disp, LV_DISPLAY_ROTATION_0);
  fill(disp, lv_color_make(0, 0, 0));
  CHECK(refresh(disp) > 0);
}

TEST_CASE("many partial redraws do not leak") {
  lv_display_t *disp = display();
  fill(disp, lv_color_make(0, 0, 0));
  lv_obj_t *dot = lv_obj_create(lv_display_get_screen_active(disp));
  lv_obj_set_size(dot, 24, 24);
  lv_obj_set_style_bg_color(dot, lv_color_make(255, 255, 255), 0);
  look("a white square moves across the screen");
  auto step = [&](int i) {
    lv_obj_set_pos(dot, (i * 7) % 296, (i * 5) % 216);
    lv_refr_now(disp);
    REQUIRE(wait_flushed(disp, 1000ms));
  };
  step(0);
  const size_t before = free_internal();
  for (int i = 1; i <= 200; i++)
    step(i);
  const size_t after = free_internal();
  MESSAGE("free internal heap before " << before << " B, after 200 redraws: " << after << " B");
  CHECK(after + 256 >= before);
  lv_obj_delete(dot);
  CHECK(refresh(disp) > 0);
}

TEST_CASE("the backlight brightness can be set and read back") {
  display();
  box().brightness(25.0f);
  const float immediate = box().brightness();
  // the LEDC applies a new duty at the start of the next PWM period
  std::this_thread::sleep_for(5ms);
  MESSAGE("brightness read right after setting 25: " << immediate
                                                     << ", 5 ms later: " << box().brightness());
  CHECK(box().brightness() == doctest::Approx(25.0f).epsilon(0.02));
  look("backlight: dim");
  std::this_thread::sleep_for(400ms);
  box().brightness(100.0f);
  std::this_thread::sleep_for(5ms);
  CHECK(box().brightness() == doctest::Approx(100.0f).epsilon(0.02));
}

TEST_CASE("touch initializes and can be polled") {
  REQUIRE(box().initialize_touch());
  for (int i = 0; i < 10; i++) {
    uint8_t n = 0, btn = 0;
    uint16_t x = 0, y = 0;
    box().touchpad_read(&n, &x, &y, &btn);
    CHECK(n <= 5);
    std::this_thread::sleep_for(20ms);
  }
}

TEST_CASE("the IMU (BOX-3) reads about 1 g at rest") {
  if (box().box_type() != espp::EspBox::BoxType::BOX3) {
    MESSAGE("not a BOX-3 (no IMU): skipped");
    return;
  }
  REQUIRE(box().initialize_imu());
  auto imu = box().imu();
  REQUIRE(imu != nullptr);
  std::error_code ec;
  float magnitude = 0;
  for (int i = 0; i < 10; i++) {
    REQUIRE(imu->update(0.01f, ec));
    REQUIRE_FALSE(ec);
    const auto a = imu->get_accelerometer();
    magnitude = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    std::this_thread::sleep_for(10ms);
  }
  MESSAGE("accelerometer magnitude: " << magnitude << " g");
  CHECK(magnitude == doctest::Approx(1.0f).epsilon(0.2));
}
