#include <algorithm>
#include <limits>

#include "m5stack-tab5.hpp"

namespace espp {

bool M5StackTab5::initialize_touch(const touch_callback_t &callback) {
  if (touch_driver_) {
    logger_.warn("Touch driver already initialized");
    return true;
  }

  logger_.info("Initializing touch controller");

  touch_callback_ = callback;

  // Determine which touch controller is present based on the detected display.
  // If the LCD has already been initialised, reuse the cached result; otherwise
  // run the I2C probe now.
  auto controller = display_controller_;
  if (controller == DisplayController::UNKNOWN) {
    controller = detect_display_controller();
  }

  using namespace std::chrono_literals;

  std::error_code ec;
  touch_i2c_device_ = internal_i2c_.add_device<uint8_t>(
      {
          .device_address = is_st_tddi(controller) ? St7123TouchDriver::DEFAULT_ADDRESS
                                                   : TouchDriver::DEFAULT_ADDRESS_2,
          // Keep the touch transaction timeout short. A touch read normally
          // completes in well under 1 ms; the bus default (200 ms, sized for the
          // IMU's large config write) would hold the shared internal I2C bus for
          // a fifth of a second whenever the ST7123 stalls, starving the IMU/RTC/
          // battery reads. Fail fast and let the next read retry instead.
          .timeout_ms = 20,
          .scl_speed_hz = internal_i2c_.config().clk_speed,
          .log_level = espp::Logger::Verbosity::WARN,
      },
      ec);
  if (!touch_i2c_device_) {
    logger_.error("Could not initialize touch I2C device: {}", ec.message());
    return false;
  }

  if (is_st_tddi(controller)) {
    // The pin we historically called "TP_RST" (IO expander 0x43 P5) is in fact
    // the ST71xx touch ENABLE line (esp-bsp's BSP_TOUCH_EN). The touch engine
    // needs a clean disable→enable (low→high) edge to boot its firmware and
    // start scanning; without it the chip answers I2C and reports correct
    // firmware/config registers but never produces coordinates. Pulse it here.
    // The ST7121 integrates the same touch engine/protocol as the ST7123 and
    // uses the same driver.
    logger_.info("{} variant detected — pulsing touch enable (0x43 P5) to start the touch engine",
                 get_display_controller_name(controller));
    touch_reset(true); // drive 0x43 P5 low  (disable / reset touch)
    std::this_thread::sleep_for(20ms);
    touch_reset(false); // drive 0x43 P5 high (enable touch)
    std::this_thread::sleep_for(50ms);

    auto driver = std::make_shared<St7123TouchDriver>(St7123TouchDriver::Config{
        // Use two separate transactions (write the register pointer, then read)
        // rather than a combined repeated-START. The longer combined transaction
        // is more prone to I/O errors when reads run from the touch interrupt
        // handler on this board.
        .write = espp::make_i2c_addressed_write(touch_i2c_device_),
        .read = espp::make_i2c_addressed_read(touch_i2c_device_),
        .write_then_read = nullptr,
        .address = St7123TouchDriver::DEFAULT_ADDRESS,
        .log_level = espp::Logger::Verbosity::WARN});
    touch_driver_ = espp::make_touch_driver(std::move(driver));

    // Now that the touch engine is actually scanning (it needed the correct DPI
    // pixel clock to run), the ST7123 drives its TP_INT line low on each new
    // touch report, so read it from the touch interrupt rather than polling.
    // Reading only when a frame is ready avoids hammering the shared internal
    // I2C bus and the mid-scan I2C stalls that aggressive polling provoked
    // (which eventually wedged the touch engine).
    //
    // TP_INT is a level: the ST7123 holds it low until the host has read the
    // report (through the last supported coordinate; ST7123 TDDI Interface
    // Protocol 6.6), and only then reports the next one. A falling edge is
    // seen once per report, so a single read that failed left the line low
    // with no edge to come: touch was dead until a reset. Level-triggered,
    // espp::Interrupt disables the pin in its ISR and re-enables it after the
    // read, so a report still pending (a failed read) raises the next read.
    touch_interrupt_pin_.interrupt_type = espp::Interrupt::Type::LOW_LEVEL;
    interrupts_.add_interrupt(touch_interrupt_pin_);
  } else {
    // ILI9881 (and UNKNOWN fallback) use a standalone GT911 touch controller
    // that requires a hardware reset via the IO expander before being used.
    logger_.info("ILI9881/default variant — using GT911 touch controller");

    touch_reset(true);
    std::this_thread::sleep_for(10ms);
    touch_reset(false);
    std::this_thread::sleep_for(50ms);

    auto driver = std::make_shared<TouchDriver>(
        TouchDriver::Config{.write = espp::make_i2c_addressed_write(touch_i2c_device_),
                            .read = espp::make_i2c_addressed_read(touch_i2c_device_),
                            .address = TouchDriver::DEFAULT_ADDRESS_2, // GT911 0x14
                            .log_level = espp::Logger::Verbosity::WARN});
    touch_driver_ = espp::make_touch_driver(std::move(driver));

    // The GT911 drives TP_INT, so read it from the touch interrupt.
    interrupts_.add_interrupt(touch_interrupt_pin_);
  }

  touchpad_input_ = std::make_shared<TouchpadInput>(
      TouchpadInput::Config{.touchpad_read = std::bind_front(&M5StackTab5::touchpad_read, this),
                            .swap_xy = false,
                            .invert_x = false,
                            .invert_y = false,
                            .log_level = espp::Logger::Verbosity::WARN});

  logger_.info("Touch controller initialized successfully");
  return true;
}

bool M5StackTab5::update_touch() {
  logger_.debug("Updating touch data");

  if (!touch_driver_) {
    logger_.error("No touch driver initialized");
    return false;
  }

  std::error_code ec;
  bool new_data = touch_driver_->update(ec);
  if (ec) {
    logger_.error("could not update touch driver: {}", ec.message());
    {
      std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
      touchpad_data_ = {};
      touch_state_ = {};
    }
    // a level-triggered TP_INT is still low after a failed read and raises
    // the next read at once: give the bus a moment instead of spinning on it
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return false;
  }
  logger_.debug("Touch driver update returned new_data={}", new_data);
  if (!new_data)
    return false;

  // every finger the controller reported; the single-point view is its primary
  const TouchState state = touch_driver_->touch_state();
  const TouchpadData temp_data = state.touchpad_data();

  logger_.debug("Touch data: num_touch_points={}, x={}, y={}, btn_state={}",
                temp_data.num_touch_points, temp_data.x, temp_data.y, temp_data.btn_state);

  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  touchpad_data_ = temp_data;
  touch_state_ = state;
  return true;
}

M5StackTab5::TouchState M5StackTab5::touch_state_convert(const TouchState &state) const {
  TouchState out = state;
  // the count never exceeds the points that exist, whatever a driver reported
  // (compared in size_t; the capacity is known to fit the count's type)
  static_assert(TouchState::MAX_TOUCH_POINTS <= std::numeric_limits<uint8_t>::max());
  const size_t count = std::min<size_t>(out.num_touch_points, out.points.size());
  out.num_touch_points = static_cast<uint8_t>(count);
  for (size_t i = 0; i < out.num_touch_points; i++) {
    // the same mapping touchpad_convert() applies to the primary point
    const auto converted = touchpad_convert(
        TouchpadData{.num_touch_points = 1, .x = out.points[i].x, .y = out.points[i].y});
    out.points[i] = {converted.x, converted.y};
  }
  return out;
}

void M5StackTab5::touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y,
                                uint8_t *btn_state) {
  std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
  *num_touch_points = touchpad_data_.num_touch_points;
  *x = touchpad_data_.x;
  *y = touchpad_data_.y;
  *btn_state = touchpad_data_.btn_state;
}

M5StackTab5::TouchpadData
M5StackTab5::touchpad_convert(const M5StackTab5::TouchpadData &data) const {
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
    temp_data.x = display_width_ - (temp_data.x + 1);
  }
  if (touch_invert_y) {
    temp_data.y = display_height_ - (temp_data.y + 1);
  }
  // get the orientation of the display
  auto rotation = lv_display_get_rotation(lv_display_get_default());
  switch (rotation) {
  case LV_DISPLAY_ROTATION_0:
    break;
  case LV_DISPLAY_ROTATION_90:
    temp_data.y = display_height_ - (temp_data.y + 1);
    std::swap(temp_data.x, temp_data.y);
    break;
  case LV_DISPLAY_ROTATION_180:
    temp_data.x = display_width_ - (temp_data.x + 1);
    temp_data.y = display_height_ - (temp_data.y + 1);
    break;
  case LV_DISPLAY_ROTATION_270:
    temp_data.x = display_width_ - (temp_data.x + 1);
    std::swap(temp_data.x, temp_data.y);
    break;
  default:
    break;
  }
  return temp_data;
}

} // namespace espp
