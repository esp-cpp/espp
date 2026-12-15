#include "smartpanlee-sc01-plus.hpp"

#include "esp_idf_version.h"
#ifndef ESP_IDF_VERSION_VAL
#define ESP_IDF_VERSION_VAL(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#endif
#ifndef ESP_IDF_VERSION
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(0, 0, 0)
#endif

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>

#include <esp_check.h>
#include <esp_heap_caps.h>
#include <esp_lcd_panel_ops.h>

namespace espp {

SmartPanleeSc01Plus::SmartPanleeSc01Plus()
    : BaseComponent("SmartPanleeSc01Plus") {}

bool SmartPanleeSc01Plus::initialize_touch(const SmartPanleeSc01Plus::touch_callback_t &callback) {
  if (touch_driver_) {
    logger_.warn("Touch already initialized, not initializing again!");
    return false;
  }

  std::error_code ec;
  touch_i2c_device_ = internal_i2c_.add_device<uint8_t>(
      {
          .device_address = TouchDriver::DEFAULT_ADDRESS,
          .timeout_ms = static_cast<int>(internal_i2c_.config().timeout_ms),
          .scl_speed_hz = internal_i2c_.config().clk_speed,
          .log_level = espp::Logger::Verbosity::WARN,
      },
      ec);
  if (!touch_i2c_device_) {
    logger_.error("Could not initialize touch I2C device: {}", ec.message());
    return false;
  }
  touch_driver_ = std::make_shared<TouchDriver>(TouchDriver::Config{
      .write = espp::make_i2c_addressed_write(touch_i2c_device_),
      .read_register = espp::make_i2c_addressed_read_register(touch_i2c_device_),
      .log_level = espp::Logger::Verbosity::WARN});

  touch_callback_ = callback;
  interrupts_.add_interrupt(touch_interrupt_pin_);
  update_touch();
  return true;
}

SmartPanleeSc01Plus::TouchpadData SmartPanleeSc01Plus::touchpad_data() const {
  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  return touchpad_data_;
}

void SmartPanleeSc01Plus::touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y,
                                        uint8_t *btn_state) {
  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  *num_touch_points = touchpad_data_.num_touch_points;
  *x = touchpad_data_.x;
  *y = touchpad_data_.y;
  *btn_state = touchpad_data_.btn_state;
}

SmartPanleeSc01Plus::TouchpadData
SmartPanleeSc01Plus::touchpad_convert(const SmartPanleeSc01Plus::TouchpadData &data) const {
  TouchpadData temp_data;
  temp_data.num_touch_points = data.num_touch_points;
  temp_data.x = data.x;
  temp_data.y = data.y;
  temp_data.btn_state = data.btn_state;
  if (temp_data.num_touch_points == 0) {
    return temp_data;
  }
  if (touch_swap_xy) {
    std::swap(temp_data.x, temp_data.y);
  }
  if (touch_invert_x) {
    temp_data.x = lcd_width_ - (temp_data.x + 1);
  }
  if (touch_invert_y) {
    temp_data.y = lcd_height_ - (temp_data.y + 1);
  }
  auto *display = lv_display_get_default();
  auto rotation = display ? lv_display_get_rotation(display) : LV_DISPLAY_ROTATION_0;
  switch (rotation) {
  case LV_DISPLAY_ROTATION_0:
    break;
  case LV_DISPLAY_ROTATION_90:
    temp_data.y = lcd_height_ - (temp_data.y + 1);
    std::swap(temp_data.x, temp_data.y);
    break;
  case LV_DISPLAY_ROTATION_180:
    temp_data.x = lcd_width_ - (temp_data.x + 1);
    temp_data.y = lcd_height_ - (temp_data.y + 1);
    break;
  case LV_DISPLAY_ROTATION_270:
    temp_data.x = lcd_width_ - (temp_data.x + 1);
    std::swap(temp_data.x, temp_data.y);
    break;
  default:
    break;
  }
  return temp_data;
}

// i80 on_color_trans_done: called from the LCD ISR when a tx_color transfer
// finished - for EVERY tx_color, LVGL's flush or a direct write_lcd_lines(),
// with no way to tell them apart. LcdTransferGate::complete() releases LVGL
// only if the finished transfer was LVGL's flush (and on the display that
// flush belongs to, not lv_display_get_default()), and wakes the task waiting
// for a direct write.
bool SmartPanleeSc01Plus::panel_io_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                                    esp_lcd_panel_io_event_data_t *edata,
                                                    void *user_ctx) {
  (void)panel_io;
  (void)edata;
  auto *board = static_cast<SmartPanleeSc01Plus *>(user_ctx);
  if (board == nullptr) {
    return false;
  }
  return board->lcd_transfer_gate_.complete();
}

bool SmartPanleeSc01Plus::initialize_lcd() {
  if (panel_io_ || backlight_) {
    logger_.warn("LCD already initialized, not initializing again!");
    return false;
  }

  esp_lcd_i80_bus_config_t bus_config = {
    .dc_gpio_num = lcd_dc_io,
    .wr_gpio_num = lcd_wr_io,
    .clk_src = LCD_CLK_SRC_DEFAULT,
    .data_gpio_nums = {lcd_d0_io, lcd_d1_io, lcd_d2_io, lcd_d3_io, lcd_d4_io, lcd_d5_io, lcd_d6_io,
                       lcd_d7_io},
    .bus_width = 8,
    .max_transfer_bytes = lcd_max_transfer_bytes,
    .dma_burst_size = 64,
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    .flags = {},
#endif
  };
  ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_config, &lcd_bus_));

  esp_lcd_panel_io_i80_config_t io_config = {
    .cs_gpio_num = lcd_cs_io,
    .pclk_hz = lcd_clock_speed_hz,
    .trans_queue_depth = 10,
    // Registered with the IO, before any transfer: every tx_color completion
    // must reach the transfer gate (see panel_io_color_trans_done()).
    .on_color_trans_done = &SmartPanleeSc01Plus::panel_io_color_trans_done,
    .user_ctx = this,
    .lcd_cmd_bits = 8,
    .lcd_param_bits = 8,
    .dc_levels =
        {
            .dc_idle_level = 0,
            .dc_cmd_level = 0,
            .dc_dummy_level = 0,
            .dc_data_level = 1,
        },
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    .flags = {},
#endif
  };
  ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(lcd_bus_, &io_config, &panel_io_));

  using namespace std::placeholders;
  display_driver_ = std::make_shared<DisplayDriver>(espp::display_drivers::Config{
      .write_command = std::bind(&SmartPanleeSc01Plus::write_command, this, _1, _2, _3),
      .lcd_send_lines =
          std::bind(&SmartPanleeSc01Plus::write_lcd_lines, this, _1, _2, _3, _4, _5, _6),
      .reset_pin = lcd_reset_io,
      .data_command_pin = GPIO_NUM_NC,
      .reset_value = false,
      .invert_colors = invert_colors,
      .swap_color_order = swap_color_order,
      .swap_xy = swap_xy,
      .mirror_x = mirror_x,
      .mirror_y = mirror_y});
  if (!display_driver_ || !display_driver_->initialize()) {
    display_driver_.reset();
    return false;
  }

  backlight_channel_configs_.push_back({.gpio = static_cast<size_t>(lcd_backlight_io),
                                        .channel = LEDC_CHANNEL_0,
                                        .timer = LEDC_TIMER_0,
                                        .output_invert = !backlight_value});
  backlight_ = std::make_shared<Led>(Led::Config{.timer = LEDC_TIMER_0,
                                                 .frequency_hz = 5000,
                                                 .channels = backlight_channel_configs_,
                                                 .duty_resolution = LEDC_TIMER_10_BIT});

  brightness(100.0f);
  return true;
}

bool SmartPanleeSc01Plus::initialize_display(size_t pixel_buffer_size) {
  if (!panel_io_ || !display_driver_) {
    logger_.error(
        "LCD not initialized, you must call initialize_lcd() before initialize_display()!");
    return false;
  }
  if (display_) {
    // Same contract as the ESP32-P4 BSPs: the display exists, so report
    // success, but never recreate it (or its draw buffers) under LVGL.
    logger_.warn("Display already initialized; ignoring re-initialization request (the pixel "
                 "buffer size cannot be changed after the first call)");
    return true;
  }

  display_ = std::make_shared<Display<Pixel>>(
      Display<Pixel>::LvglConfig{
          .width = lcd_width_,
          .height = lcd_height_,
          .flush_callback =
              [this](lv_display_t *disp, const lv_area_t *area, uint8_t *color_map) {
                if (display_driver_) {
                  // The flush reaches write_lcd_lines() through the display
                  // driver with the FLUSH flag set, but without the display:
                  // record which one it is, so only that one is released.
                  flush_display_.store(disp, std::memory_order_release);
                  display_driver_->flush(disp, area, color_map);
                }
              },
          .rotation_callback =
              [this](const DisplayRotation &new_rotation) {
                if (display_driver_) {
                  display_driver_->set_rotation(new_rotation);
                }
              },
          .rotation = rotation},
      Display<Pixel>::OledConfig{
          .set_brightness_callback =
              [this](float brightness) { this->brightness(brightness * 100); },
          .get_brightness_callback = [this]() { return this->brightness() / 100.0f; }},
      Display<Pixel>::DynamicMemoryConfig{
          .pixel_buffer_size = pixel_buffer_size,
          .double_buffered = true,
          .allocation_flags = MALLOC_CAP_8BIT | MALLOC_CAP_DMA,
      });

  touchpad_input_ = std::make_shared<TouchpadInput>(TouchpadInput::Config{
      .touchpad_read =
          std::bind(&SmartPanleeSc01Plus::touchpad_read, this, std::placeholders::_1,
                    std::placeholders::_2, std::placeholders::_3, std::placeholders::_4),
      .swap_xy = touch_swap_xy,
      .invert_x = touch_invert_x,
      .invert_y = touch_invert_y,
      .log_level = espp::Logger::Verbosity::WARN});

  return true;
}

void SmartPanleeSc01Plus::brightness(float brightness) {
  if (!backlight_) {
    return;
  }
  backlight_->set_duty(backlight_channel_configs_.front().channel,
                       std::clamp(brightness, 0.0f, 100.0f));
}

float SmartPanleeSc01Plus::brightness() const {
  if (!backlight_) {
    return 0.0f;
  }
  auto duty = backlight_->get_duty(backlight_channel_configs_.front().channel);
  return duty.value_or(0.0f);
}

size_t SmartPanleeSc01Plus::rotated_display_width() const {
  // Rotation of the BSP's own display, not lv_display_get_default() (an app
  // may create another LVGL display and make it the default); before
  // initialize_display(), the rotation it will be created with.
  auto rot = display_ ? lv_display_get_rotation(display_->get_lvgl_display())
                      : static_cast<lv_display_rotation_t>(rotation);
  switch (rot) {
  case LV_DISPLAY_ROTATION_90:
  case LV_DISPLAY_ROTATION_270:
    return lcd_height_;
  case LV_DISPLAY_ROTATION_0:
  case LV_DISPLAY_ROTATION_180:
  default:
    return lcd_width_;
  }
}

size_t SmartPanleeSc01Plus::rotated_display_height() const {
  // Rotation of the BSP's own display, not lv_display_get_default() (an app
  // may create another LVGL display and make it the default); before
  // initialize_display(), the rotation it will be created with.
  auto rot = display_ ? lv_display_get_rotation(display_->get_lvgl_display())
                      : static_cast<lv_display_rotation_t>(rotation);
  switch (rot) {
  case LV_DISPLAY_ROTATION_90:
  case LV_DISPLAY_ROTATION_270:
    return lcd_width_;
  case LV_DISPLAY_ROTATION_0:
  case LV_DISPLAY_ROTATION_180:
  default:
    return lcd_height_;
  }
}

bool SmartPanleeSc01Plus::initialize_sdcard(const SmartPanleeSc01Plus::SdCardConfig &config) {
  if (sdcard_) {
    logger_.error("SD card already initialized!");
    return false;
  }

  logger_.info("Initializing SD card");
  // The card is on its own SPI bus (SPI2): the component initializes the bus
  // and frees it again when the card is released.
  const auto pins = sd_card_pins();
  espp::SdCard::SpiConfig spi;
  spi.host = SPI2_HOST;
  spi.cs = pins.cs;
  spi.initialize_bus = true;
  spi.mosi = pins.mosi;
  spi.miso = pins.miso;
  spi.sclk = pins.clk;
  spi.max_transfer_size = 4 * 1024;
  spi.frequency_khz = SDMMC_FREQ_HIGHSPEED;
  sdcard_ = std::make_unique<espp::SdCard>(espp::SdCard::Config{
      .interface = spi,
      .mount_point = mount_point,
      .format_if_mount_failed = config.format_if_mount_failed,
      .max_files = config.max_files,
      .allocation_unit_size = config.allocation_unit_size,
      .log_level = get_log_level(),
  });
  std::error_code ec;
  if (!sdcard_->initialize(ec)) {
    logger_.error("Failed to initialize the SD card: {}", ec.message());
    sdcard_.reset();
    return false;
  }
  logger_.info("Filesystem mounted at {}", mount_point);

  return true;
}

bool SmartPanleeSc01Plus::initialize_sdcard() { return initialize_sdcard(SdCardConfig{}); }

bool SmartPanleeSc01Plus::is_sd_card_available() const { return sdcard_ && sdcard_->is_mounted(); }

bool SmartPanleeSc01Plus::get_sd_card_info(uint32_t *size_mb, uint32_t *free_mb) const {
  if (!sdcard_) {
    return false;
  }
  const auto volume = sdcard_->volume_info();
  if (!volume) {
    logger_.error("Failed to get SD card information (volume not mounted)");
    return false;
  }
  if (size_mb) {
    *size_mb = volume->total_bytes / (1024 * 1024);
  }
  if (free_mb) {
    *free_mb = volume->free_bytes / (1024 * 1024);
  }
  return true;
}

bool SmartPanleeSc01Plus::update_touch() {
  if (!touch_driver_) {
    return false;
  }

  // Read fresh data from the controller, then pull the cached touch point out of
  // the driver via the espp touch-device interface (update() + get_touch_point()).
  std::error_code ec;
  bool new_data = touch_driver_->update(ec);
  if (ec) {
    logger_.error("Could not update touch driver: {}", ec.message());
    std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
    touchpad_data_ = {};
    return false;
  }
  if (!new_data) {
    return false;
  }

  TouchpadData temp_data;
  touch_driver_->get_touch_point(&temp_data.num_touch_points, &temp_data.x, &temp_data.y);
  temp_data.btn_state = touch_driver_->get_home_button_state();

  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  bool changed = temp_data != touchpad_data_;
  touchpad_data_ = temp_data;
  return changed;
}

void SmartPanleeSc01Plus::write_command(uint8_t command, std::span<const uint8_t> parameters,
                                        uint32_t user_data) {
  (void)user_data;
  const uint8_t *data = parameters.empty() ? nullptr : parameters.data();
  ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(panel_io_, command, data, parameters.size()));
}

void SmartPanleeSc01Plus::write_lcd_lines(int xs, int ys, int xe, int ye, const uint8_t *data,
                                          uint32_t user_data) {
  if (panel_io_ == nullptr) {
    return;
  }
  // LVGL's flush reaches here through the display driver with the FLUSH flag:
  // it must be released exactly once, when its transfer finished (or now, if
  // it is not drawn).
  static constexpr uint32_t flush_bit = 1u
                                        << static_cast<uint32_t>(display_drivers::Flags::FLUSH_BIT);
  lv_display_t *flush_display =
      (user_data & flush_bit) != 0 ? flush_display_.load(std::memory_order_acquire) : nullptr;
  if (data == nullptr || xs < 0 || ys < 0 || xe < xs || ye < ys) {
    logger_.error("lcd_send_lines: Bad region or null data: ({},{}) to ({},{})", xs, ys, xe, ye);
    if (flush_display != nullptr) {
      lv_display_flush_ready(flush_display);
    }
    return;
  }
  // Window + pixels as one operation, serialized with every other draw
  // through the transfer gate: the i80 panel IO is not thread-safe, and a
  // window set by one task must not be followed by another task's pixels.
  esp_err_t err = ESP_OK;
  auto issue = [&]() {
    std::array<uint8_t, 4> window = {
        static_cast<uint8_t>((xs >> 8) & 0xFF),
        static_cast<uint8_t>(xs & 0xFF),
        static_cast<uint8_t>((xe >> 8) & 0xFF),
        static_cast<uint8_t>(xe & 0xFF),
    };
    err = esp_lcd_panel_io_tx_param(panel_io_, static_cast<uint8_t>(DisplayDriver::Command::caset),
                                    window.data(), window.size());
    if (err != ESP_OK) {
      return false;
    }
    window = {
        static_cast<uint8_t>((ys >> 8) & 0xFF),
        static_cast<uint8_t>(ys & 0xFF),
        static_cast<uint8_t>((ye >> 8) & 0xFF),
        static_cast<uint8_t>(ye & 0xFF),
    };
    err = esp_lcd_panel_io_tx_param(panel_io_, static_cast<uint8_t>(DisplayDriver::Command::raset),
                                    window.data(), window.size());
    if (err != ESP_OK) {
      return false;
    }
    size_t width = static_cast<size_t>(xe - xs + 1);
    size_t height = static_cast<size_t>(ye - ys + 1);
    size_t num_bytes = width * height * sizeof(Pixel);
    err = esp_lcd_panel_io_tx_color(panel_io_, static_cast<int>(DisplayDriver::Command::ramwr),
                                    data, num_bytes);
    return err == ESP_OK;
  };
  bool ok;
  if (flush_display != nullptr) {
    // Left in flight: the transfer-done ISR releases LVGL, which renders the
    // next area meanwhile. A failed draw is released by the gate at once.
    ok = lcd_transfer_gate_.flush(flush_display, issue) == LcdTransferGate::FlushResult::IN_FLIGHT;
  } else {
    // A direct write (or one without the FLUSH flag): blocks until the panel
    // finished reading data, and never releases LVGL's flush.
    ok = lcd_transfer_gate_.draw_and_wait(issue);
  }
  if (err != ESP_OK) {
    logger_.error_rate_limited("lcd_send_lines: panel IO transfer failed: {}",
                               esp_err_to_name(err));
  } else if (!ok) {
    logger_.warn_rate_limited("lcd_send_lines: the panel transfer did not complete");
  }
}

} // namespace espp
