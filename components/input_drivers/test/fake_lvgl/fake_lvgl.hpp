#pragma once

// The part of LVGL 9 that the input drivers use: input devices that the test reads
// itself, and a display with a size.

#include <cstdint>
#include <memory>
#include <vector>

enum lv_indev_type_t {
  LV_INDEV_TYPE_NONE,
  LV_INDEV_TYPE_POINTER,
  LV_INDEV_TYPE_KEYPAD,
  LV_INDEV_TYPE_BUTTON,
  LV_INDEV_TYPE_ENCODER
};
enum lv_indev_state_t { LV_INDEV_STATE_RELEASED, LV_INDEV_STATE_PRESSED };
struct lv_point_t {
  int32_t x, y;
};
struct lv_indev_data_t {
  lv_point_t point{};
  uint32_t key{0};
  uint32_t btn_id{0};
  int16_t enc_diff{0};
  lv_indev_state_t state{LV_INDEV_STATE_RELEASED};
};
struct lv_indev_t;
using lv_indev_read_cb_t = void (*)(lv_indev_t *, lv_indev_data_t *);
struct lv_indev_t {
  lv_indev_type_t type{LV_INDEV_TYPE_NONE};
  lv_indev_read_cb_t read_cb{nullptr};
  void *user_data{nullptr};
};
struct lv_display_t {
  int32_t width{320}, height{240};
};

namespace fake_lvgl {
inline std::vector<std::unique_ptr<lv_indev_t>> devices;
inline lv_display_t display;
/// What LVGL would get from the device now.
inline lv_indev_data_t read(lv_indev_t *device) {
  lv_indev_data_t data;
  device->read_cb(device, &data);
  return data;
}
} // namespace fake_lvgl

inline lv_indev_t *lv_indev_create() {
  return fake_lvgl::devices.emplace_back(std::make_unique<lv_indev_t>()).get();
}
inline void lv_indev_delete(const lv_indev_t *device) {
  std::erase_if(fake_lvgl::devices, [&](const auto &one) { return one.get() == device; });
}
inline void lv_indev_set_type(lv_indev_t *device, lv_indev_type_t type) { device->type = type; }
inline void lv_indev_set_read_cb(lv_indev_t *device, lv_indev_read_cb_t read_cb) {
  device->read_cb = read_cb;
}
inline void lv_indev_set_user_data(lv_indev_t *device, void *data) { device->user_data = data; }
inline void *lv_indev_get_user_data(const lv_indev_t *device) { return device->user_data; }
inline lv_display_t *lv_display_get_default() { return &fake_lvgl::display; }
inline int32_t lv_display_get_horizontal_resolution(const lv_display_t *display) {
  return display->width;
}
inline int32_t lv_display_get_vertical_resolution(const lv_display_t *display) {
  return display->height;
}
