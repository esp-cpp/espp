#include "esp32-p4-function-ev-board.hpp"

using namespace espp;

////////////////////////
//  Camera Functions  //
////////////////////////

espp::Camera::Config
Esp32P4FunctionEvBoard::camera_config(const espp::Camera::frame_callback_t &on_frame) {
  return {
      // The sensor's SCCB shares the internal I2C bus (SDA=7 / SCL=8) with the
      // touch controller and the audio codec: the camera adds its sensor to
      // that bus instead of creating a second master on the same pins. 100 kHz
      // because some sensors are unreliable faster while they are probed.
      .sccb = {.bus = internal_i2c_.native_bus_handle(), .frequency_hz = 100'000},
      // Reset and power-down are not connected on this board; the sensor
      // comes up on power. The MIPI D-PHY is powered by the on-chip LDO that
      // the display also uses, which the pipeline acquires as a shared channel.
      .interface =
          espp::Camera::CsiConfig{
              .reset_pin = camera_reset_io,
              .pwdn_pin = camera_pwdn_io,
          },
      .format = espp::Camera::PixelFormat::RGB565,
      .on_frame = on_frame,
      .task_config = {.name = "p4_ev_camera",
                      .stack_size_bytes = 6144,
                      .priority = 5,
                      .core_id = 0},
  };
}

bool Esp32P4FunctionEvBoard::initialize_camera(const espp::Camera::Config &config) {
  logger_.info("Initializing camera (MIPI-CSI)");
  if (!camera_) {
    camera_ = std::make_unique<espp::Camera>(config);
    return camera_->start();
  }
  if (camera_->is_running()) {
    // Idempotent, matching the other initialize_* methods: keep the running
    // camera (its callback and configuration) and report success. Call
    // stop_camera() first to change them.
    logger_.warn("Camera already initialized");
    return true;
  }
  // stopped (or stopping): start afresh with this configuration
  return camera_->start(config);
}

bool Esp32P4FunctionEvBoard::initialize_camera(const camera_frame_callback_t &callback,
                                               const espp::Task::BaseConfig &task_config) {
  if (!callback) {
    logger_.error("A callback is required to receive camera frames");
    return false;
  }
  auto config = camera_config([callback](const espp::Camera::Frame &frame) {
    callback(frame.data, frame.width, frame.height, frame.size);
  });
  config.task_config = task_config;
  return initialize_camera(config);
}

void Esp32P4FunctionEvBoard::stop_camera() {
  if (camera_) {
    camera_->stop();
  }
}

uint16_t Esp32P4FunctionEvBoard::camera_width() const { return camera_ ? camera_->width() : 0; }

uint16_t Esp32P4FunctionEvBoard::camera_height() const { return camera_ ? camera_->height() : 0; }
