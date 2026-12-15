#include "matouch-rotary-display.hpp"

#include <array>
#include <atomic>

using namespace espp;

MatouchRotaryDisplay::MatouchRotaryDisplay()
    : BaseComponent("MatouchRotaryDisplay") {}

espp::I2c &MatouchRotaryDisplay::internal_i2c() { return internal_i2c_; }

espp::Interrupt &MatouchRotaryDisplay::interrupts() { return interrupts_; }

////////////////////////
// Encoder Functions  //
////////////////////////

bool MatouchRotaryDisplay::initialize_encoder() {
  if (!display_) {
    logger_.warn(
        "You should call initialize_display() before initialize_encoders(), otherwise lvgl "
        "will not properly handle the encoder input!");
  }
  logger_.info("Initializing encoders");

  encoder_ = std::make_shared<Encoder>(Encoder::Config{.a_gpio = encoder_a,
                                                       .b_gpio = encoder_b,
                                                       .high_limit = 8192,
                                                       .low_limit = -8192,
                                                       .counts_per_revolution = 60,
                                                       .log_level = espp::Logger::Verbosity::WARN});
  if (!encoder_) {
    logger_.error("Could not initialize encoder!");
    return false;
  }
  return encoder_->start();
}

std::shared_ptr<MatouchRotaryDisplay::Encoder> MatouchRotaryDisplay::encoder() const {
  return encoder_;
}

int MatouchRotaryDisplay::encoder_value() {
  if (!encoder_) {
    return 0;
  }
  return encoder_->get_count();
}

////////////////////////
// Button Functions   //
////////////////////////

bool MatouchRotaryDisplay::initialize_button(
    const MatouchRotaryDisplay::button_callback_t &callback) {
  if (!display_) {
    logger_.warn("You should call initialize_display() before initialize_buttons(), otherwise lvgl "
                 "will not properly handle the button input!");
  }
  logger_.info("Initializing buttons");

  // save the callback
  button_callback_ = callback;

  // configure the button
  interrupts_.add_interrupt(button_interrupt_pin_);
  button_initialized_ = true;
  return true;
}

bool MatouchRotaryDisplay::button_state() const {
  if (!button_initialized_) {
    return false;
  }
  return interrupts_.is_active(button_interrupt_pin_);
}

////////////////////////
// Touchpad Functions //
////////////////////////

bool MatouchRotaryDisplay::initialize_touch(
    const MatouchRotaryDisplay::touch_callback_t &callback) {
  if (cst816_) {
    logger_.warn("Touchpad already initialized, not initializing again!");
    return false;
  }
  logger_.info("Initializing touch input");

  std::error_code ec;
  touch_i2c_device_ = internal_i2c_.add_device<uint8_t>(
      {
          .device_address = espp::Cst816::DEFAULT_ADDRESS,
          .timeout_ms = static_cast<int>(internal_i2c_.config().timeout_ms),
          .scl_speed_hz = internal_i2c_.config().clk_speed,
          .log_level = espp::Logger::Verbosity::WARN,
      },
      ec);
  if (!touch_i2c_device_) {
    logger_.error("Could not initialize touch I2C device: {}", ec.message());
    return false;
  }
  cst816_ = std::make_shared<espp::Cst816>(
      espp::Cst816::Config{.write = espp::make_i2c_addressed_write(touch_i2c_device_),
                           .read = espp::make_i2c_addressed_read(touch_i2c_device_),
                           .log_level = espp::Logger::Verbosity::WARN});

  // save the callback
  touch_callback_ = callback;

  // configure the touchpad
  interrupts_.add_interrupt(touch_interrupt_pin_);
  return true;
}

bool MatouchRotaryDisplay::update_cst816() {
  // ensure the cst816 is initialized
  if (!cst816_) {
    return false;
  }
  // get the latest data from the device
  std::error_code ec;
  bool new_data = cst816_->update(ec);
  if (ec) {
    logger_.error("could not update cst816: {}\n", ec.message());
    std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
    touchpad_data_ = {};
    return false;
  }
  if (!new_data) {
    return false;
  }
  // get the latest data from the touchpad
  TouchpadData temp_data;
  cst816_->get_touch_point(&temp_data.num_touch_points, &temp_data.x, &temp_data.y);
  temp_data.btn_state = cst816_->get_home_button_state();
  // update the touchpad data
  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  touchpad_data_ = temp_data;
  return true;
}

std::shared_ptr<espp::TouchpadInput> MatouchRotaryDisplay::touchpad_input() const {
  return touchpad_input_;
}

MatouchRotaryDisplay::TouchpadData MatouchRotaryDisplay::touchpad_data() const {
  return touchpad_data_;
}

void MatouchRotaryDisplay::touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y,
                                         uint8_t *btn_state) {
  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  *num_touch_points = touchpad_data_.num_touch_points;
  *x = touchpad_data_.x;
  *y = touchpad_data_.y;
  *btn_state = touchpad_data_.btn_state;
}

MatouchRotaryDisplay::TouchpadData
MatouchRotaryDisplay::touchpad_convert(const MatouchRotaryDisplay::TouchpadData &data) const {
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
  // get the orientation of the display
  auto rotation = lv_display_get_rotation(lv_display_get_default());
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

////////////////////////
// Display Functions //
////////////////////////

// the user flag for the callbacks does two things:
// 1. Provides the GPIO level for the data/command pin, and
// 2. Sets some bits for other signaling (such as LVGL FLUSH)
static constexpr int FLUSH_BIT = (1 << (int)espp::display_drivers::Flags::FLUSH_BIT);
static constexpr int DC_LEVEL_BIT = (1 << (int)espp::display_drivers::Flags::DC_LEVEL_BIT);

// The LVGL display whose flush queued the in-flight FLUSH transaction,
// recorded by the flush callback in initialize_display(). The SPI
// post-transaction callback releases exactly this display, not
// lv_display_get_default(): an application that creates another LVGL display
// (and makes it the default) would otherwise have that one released instead,
// and this display would wait on its flush forever.
static std::atomic<lv_display_t *> flush_display{nullptr};

static void IRAM_ATTR lcd_spi_flush_ready(uint32_t) {
  lv_display_t *disp = flush_display.load(std::memory_order_acquire);
  if (disp != nullptr) {
    lv_display_flush_ready(disp);
  }
}

bool MatouchRotaryDisplay::initialize_lcd() {
  if (lcd_ || backlight_) {
    logger_.warn("LCD already initialized, not initializing again!");
    return false;
  }

  lcd_spi_ = std::make_unique<Spi>(Spi::Config{
      .host = lcd_spi_num,
      .sclk_io_num = lcd_sclk_io,
      .mosi_io_num = lcd_mosi_io,
      .miso_io_num = GPIO_NUM_NC,
      .max_transfer_sz = SPI_MAX_TRANSFER_BYTES,
      .log_level = get_log_level(),
  });
  lcd_ = std::make_unique<SpiPanelIo>(SpiPanelIo::Config{
      .spi = lcd_spi_.get(),
      .device_config =
          {
              .mode = 0,
              .clock_speed_hz = lcd_clock_speed,
              .input_delay_ns = 0,
              .cs_io_num = lcd_cs_io,
              .queue_size = 6,
          },
      .data_command_io = lcd_dc_io,
      .data_command_bit_mask = DC_LEVEL_BIT,
      .post_transaction_callback_bit_mask = FLUSH_BIT,
      .post_transaction_callback = lcd_spi_flush_ready,
      .log_level = get_log_level(),
  });
  if (!lcd_->initialized()) {
    lcd_.reset();
    lcd_spi_.reset();
    return false;
  }
  display_driver_ = std::make_shared<DisplayDriver>(
      espp::display_drivers::Config{.panel_io = lcd_.get(),
                                    .write_command = nullptr,
                                    .read_command = nullptr,
                                    .lcd_send_lines = nullptr,
                                    .reset_pin = lcd_reset_io,
                                    .data_command_pin = lcd_dc_io,
                                    .reset_value = reset_value,
                                    .invert_colors = invert_colors,
                                    .swap_color_order = swap_color_order,
                                    .mirror_x = mirror_x,
                                    .mirror_y = mirror_y});
  if (!display_driver_ || !display_driver_->initialize()) {
    display_driver_.reset();
    lcd_.reset();
    lcd_spi_.reset();
    return false;
  }
  // Initialize backlight PWM (moved out of Display)
  backlight_channel_configs_.push_back({.gpio = static_cast<size_t>(backlight_io),
                                        .channel = LEDC_CHANNEL_0,
                                        .timer = LEDC_TIMER_0,
                                        .output_invert = !backlight_value});
  backlight_ =
      std::make_shared<espp::Led>((espp::Led::Config{.timer = LEDC_TIMER_0,
                                                     .frequency_hz = 5000,
                                                     .channels = backlight_channel_configs_,
                                                     .duty_resolution = LEDC_TIMER_10_BIT}));
  brightness(100.0f);
  return true;
}

bool MatouchRotaryDisplay::initialize_display(size_t pixel_buffer_size) {
  if (!lcd_) {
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
  // initialize the display / lvgl
  using namespace std::chrono_literals;
  display_ = std::make_shared<Display<Pixel>>(
      Display<Pixel>::LvglConfig{
          .width = lcd_width_,
          .height = lcd_height_,
          .flush_callback =
              [this](lv_display_t *disp, const lv_area_t *area, uint8_t *color_map) {
                if (display_driver_) {
                  flush_display.store(disp, std::memory_order_release);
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
              [this](float brightness) { this->brightness(brightness * 100.0f); },
          .get_brightness_callback = [this]() { return this->brightness() / 100.0f; }},
      Display<Pixel>::DynamicMemoryConfig{
          .pixel_buffer_size = pixel_buffer_size,
          .double_buffered = true,
          .allocation_flags = MALLOC_CAP_8BIT | MALLOC_CAP_DMA,
      });

  touchpad_input_ = std::make_shared<espp::TouchpadInput>(espp::TouchpadInput::Config{
      .touchpad_read =
          std::bind(&MatouchRotaryDisplay::touchpad_read, this, std::placeholders::_1,
                    std::placeholders::_2, std::placeholders::_3, std::placeholders::_4),
      .swap_xy = touch_swap_xy,
      .invert_x = touch_invert_x,
      .invert_y = touch_invert_y,
      .log_level = espp::Logger::Verbosity::WARN});

  frame_buffer0_ =
      (uint8_t *)heap_caps_malloc(frame_buffer_size, MALLOC_CAP_8BIT | MALLOC_CAP_SPIRAM);
  frame_buffer1_ =
      (uint8_t *)heap_caps_malloc(frame_buffer_size, MALLOC_CAP_8BIT | MALLOC_CAP_SPIRAM);
  return true;
}

std::shared_ptr<espp::Display<MatouchRotaryDisplay::Pixel>> MatouchRotaryDisplay::display() const {
  return display_;
}

void MatouchRotaryDisplay::lcd_wait_lines() {
  if (lcd_) {
    lcd_->wait();
  }
}

void MatouchRotaryDisplay::write_lcd_frame(const uint16_t xs, const uint16_t ys,
                                           const uint16_t width, const uint16_t height,
                                           uint8_t *data) {
  if (!display_driver_) {
    return;
  }
  if (data) {
    // have data, fill the area with the color data
    lv_area_t area{.x1 = (lv_coord_t)(xs),
                   .y1 = (lv_coord_t)(ys),
                   .x2 = (lv_coord_t)(xs + width - 1),
                   .y2 = (lv_coord_t)(ys + height - 1)};
    display_driver_->fill(nullptr, &area, data);
  } else {
    // don't have data, so clear the area (set to 0)
    display_driver_->clear(xs, ys, width, height);
  }
}

void MatouchRotaryDisplay::write_lcd_lines(int xs, int ys, int xe, int ye, const uint8_t *data,
                                           uint32_t user_data) {
  if (!display_driver_) {
    return;
  }
  if (data == nullptr) {
    logger_.error("lcd_send_lines: Null data for ({},{}) to ({},{})", xs, ys, xe, ye);
    return;
  }
  if (xs < 0 || ys < 0 || xe < xs || ye < ys) {
    logger_.error("lcd_send_lines: Bad region: ({},{}) to ({},{})", xs, ys, xe, ye);
    return;
  }
  size_t width = static_cast<size_t>(xe - xs + 1);
  size_t height = static_cast<size_t>(ye - ys + 1);
  size_t length = width * height * lcd_bytes_per_pixel;
  // Through the display driver, under the lock its LVGL flush holds: the
  // window and memory-write commands of a draw from another task cannot
  // interleave with LVGL's.
  display_driver_->write_lines(xs, ys, xe, ye, data, length, user_data);
}

MatouchRotaryDisplay::Pixel *MatouchRotaryDisplay::vram0() const {
  if (!display_) {
    return nullptr;
  }
  return display_->vram0();
}

MatouchRotaryDisplay::Pixel *MatouchRotaryDisplay::vram1() const {
  if (!display_) {
    return nullptr;
  }
  return display_->vram1();
}

uint8_t *MatouchRotaryDisplay::frame_buffer0() const { return frame_buffer0_; }

uint8_t *MatouchRotaryDisplay::frame_buffer1() const { return frame_buffer1_; }

void MatouchRotaryDisplay::brightness(float brightness) {
  brightness = std::clamp(brightness, 0.0f, 100.0f);
  if (backlight_) {
    backlight_->set_duty(backlight_channel_configs_[0].channel, brightness);
  }
}

float MatouchRotaryDisplay::brightness() const {
  if (backlight_) {
    auto maybe_duty = backlight_->get_duty(backlight_channel_configs_[0].channel);
    if (maybe_duty.has_value()) {
      return maybe_duty.value();
    }
  }
  return 0.0f; // if no backlight, return 0
}

size_t MatouchRotaryDisplay::rotated_display_width() const {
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

size_t MatouchRotaryDisplay::rotated_display_height() const {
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
