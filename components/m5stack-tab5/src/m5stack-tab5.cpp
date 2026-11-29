#include "m5stack-tab5.hpp"

#include <driver/gpio.h>
#include <esp_check.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

// Display, touch, audio, camera, and IMU implementations are split into
// separate compilation units to match the esp-box structure.

namespace espp {

M5StackTab5::M5StackTab5()
    : BaseComponent("M5StackTab5") {}

bool M5StackTab5::initialize_io_expanders() {
  logger_.info("Initializing IO expanders (0x43, 0x44)");
  std::error_code ec;
  ioexp_0x43_i2c_device_ = internal_i2c_.add_device<uint8_t>(
      {
          .device_address = 0x43,
          .timeout_ms = static_cast<int>(internal_i2c_.config().timeout_ms),
          .scl_speed_hz = internal_i2c_.config().clk_speed,
          .log_level = Logger::Verbosity::WARN,
      },
      ec);
  if (!ioexp_0x43_i2c_device_) {
    logger_.error("Could not initialize IO expander 0x43 I2C device: {}", ec.message());
    return false;
  }
  ioexp_0x44_i2c_device_ = internal_i2c_.add_device<uint8_t>(
      {
          .device_address = 0x44,
          .timeout_ms = static_cast<int>(internal_i2c_.config().timeout_ms),
          .scl_speed_hz = internal_i2c_.config().clk_speed,
          .log_level = Logger::Verbosity::WARN,
      },
      ec);
  if (!ioexp_0x44_i2c_device_) {
    logger_.error("Could not initialize IO expander 0x44 I2C device: {}", ec.message());
    return false;
  }
  ioexp_0x43_ = std::make_shared<IoExpander>(IoExpander::Config{
      .device_address = 0x43,
      .direction_mask = IOX_0x43_DIRECTION_MASK,
      .initial_output = IOX_0x43_DEFAULT_OUTPUTS,
      .high_z_mask = IOX_0x43_HIGH_Z_MASK,
      .pull_up_mask = IOX_0x43_PULL_UPS,
      .pull_down_mask = IOX_0x43_PULL_DOWNS,
      .write = espp::make_i2c_addressed_write(ioexp_0x43_i2c_device_),
      .write_then_read = espp::make_i2c_addressed_write_then_read(ioexp_0x43_i2c_device_),
      .log_level = Logger::Verbosity::WARN});
  ioexp_0x44_ = std::make_shared<IoExpander>(IoExpander::Config{
      .device_address = 0x44,
      .direction_mask = IOX_0x44_DIRECTION_MASK,
      .initial_output = IOX_0x44_DEFAULT_OUTPUTS,
      .high_z_mask = IOX_0x44_HIGH_Z_MASK,
      .pull_up_mask = IOX_0x44_PULL_UPS,
      .pull_down_mask = IOX_0x44_PULL_DOWNS,
      .write = espp::make_i2c_addressed_write(ioexp_0x44_i2c_device_),
      .write_then_read = espp::make_i2c_addressed_write_then_read(ioexp_0x44_i2c_device_),
      .log_level = Logger::Verbosity::WARN});

  logger_.info("IO expanders initialized");
  return true;
}

bool M5StackTab5::lcd_reset(bool assert_reset) {
  return set_io_expander_output(0x43, IO43_BIT_LCD_RST, !assert_reset);
}

bool M5StackTab5::touch_reset(bool assert_reset) {
  return set_io_expander_output(0x43, IO43_BIT_TP_RST, !assert_reset);
}

bool M5StackTab5::set_speaker_enabled(bool enable) {
  return set_io_expander_output(0x43, IO43_BIT_SPK_EN, enable);
}

bool M5StackTab5::set_charging_enabled(bool enable) {
  std::lock_guard<std::mutex> lock(charging_mutex_);
  charging_requested_ = enable;
  if (enable && charging_paused_for_audio_) {
    // playback holds the charger off; the request is applied when it resumes
    return true;
  }
  charger_changed_at_ = std::chrono::steady_clock::now();
  return set_io_expander_output(0x44, IO44_BIT_CHG_EN, enable);
}

bool M5StackTab5::get_charging_status() {
  auto state = get_io_expander_input(0x44, IO44_BIT_CHG_STAT);
  return state.value_or(false);
}

bool M5StackTab5::set_usb_a_power(bool enable) {
  // USB_5V_EN_PIN is a bit mask; the expander helper takes the bit index
  return set_io_expander_output(0x44, static_cast<uint8_t>(__builtin_ctz(USB_5V_EN_PIN)), enable);
}

bool M5StackTab5::set_io_expander_output(uint8_t address, uint8_t bit, bool level) {
  std::error_code ec;
  IoExpander *io = nullptr;
  if (address == 0x43)
    io = ioexp_0x43_.get();
  else if (address == 0x44)
    io = ioexp_0x44_.get();
  if (!io)
    return false;
  if (level)
    return io->set_pins(1u << bit, ec);
  else
    return io->clear_pins(1u << bit, ec);
}

std::optional<bool> M5StackTab5::get_io_expander_output(uint8_t address, uint8_t bit) {
  std::error_code ec;
  IoExpander *io = nullptr;
  if (address == 0x43)
    io = ioexp_0x43_.get();
  else if (address == 0x44)
    io = ioexp_0x44_.get();
  if (!io)
    return std::nullopt;
  uint8_t val = io->get_output(ec);
  if (ec)
    return std::nullopt;
  return (val >> bit) & 0x1u;
}

std::optional<bool> M5StackTab5::get_io_expander_input(uint8_t address, uint8_t bit) {
  std::error_code ec;
  IoExpander *io = nullptr;
  if (address == 0x43)
    io = ioexp_0x43_.get();
  else if (address == 0x44)
    io = ioexp_0x44_.get();
  if (!io)
    return std::nullopt;
  uint8_t val = io->get_input(ec);
  if (ec)
    return std::nullopt;
  return (val >> bit) & 0x1u;
}

void M5StackTab5::set_backlight_enabled(bool enable) {
  // If backlight is wired through expander in future, route here.
  // For now, drive the local GPIO.
  gpio_set_level(lcd_backlight_io, enable ? 1 : 0);
}

std::optional<bool> M5StackTab5::is_backlight_enabled() const {
  return gpio_get_level(lcd_backlight_io) != 0;
}

// (Video/display, touch, audio, camera, and IMU are implemented in
// video.cpp, touchpad.cpp, audio.cpp, camera.cpp, and imu.cpp respectively.)

} // namespace espp
