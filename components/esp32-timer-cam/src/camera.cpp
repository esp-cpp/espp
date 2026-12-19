#include "esp32-timer-cam.hpp"

using namespace espp;

////////////////////////
//  Camera Functions  //
////////////////////////

I2c &EspTimerCam::camera_i2c() {
  std::lock_guard<std::mutex> lock(camera_i2c_mutex_);
  if (!camera_i2c_) {
    // The OV3660's SCCB has its own pins, apart from the internal bus (RTC)
    camera_i2c_ = std::make_unique<I2c>(I2c::Config{
        .port = camera_i2c_port,
        .sda_io_num = camera_sda_pin,
        .scl_io_num = camera_scl_pin,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
    });
  }
  return *camera_i2c_;
}

espp::Camera::Config EspTimerCam::camera_config(const espp::Camera::frame_callback_t &on_frame) {
  return {
      .sccb = {.bus = camera_i2c().native_bus_handle()},
      .interface =
          espp::Camera::DvpConfig{
              .data_pins = {camera_d0_pin, camera_d1_pin, camera_d2_pin, camera_d3_pin,
                            camera_d4_pin, camera_d5_pin, camera_d6_pin, camera_d7_pin},
              .vsync_pin = camera_vsync_pin,
              .href_pin = camera_href_pin,
              .pclk_pin = camera_pclk_pin,
              .xclk_pin = camera_xclk_pin,
              .xclk_frequency_hz = camera_xclk_freq,
              // the LED uses LEDC timer 2 / channel 5
              .xclk_ledc_timer = 0,
              .xclk_ledc_channel = 0,
              .reset_pin = camera_reset_pin,
              .jpeg_quality = 12,
          },
      .format = espp::Camera::PixelFormat::JPEG,
      .max_width = 640,
      .on_frame = on_frame,
      .task_config = {.name = "timer_cam_camera",
                      .stack_size_bytes = 6144,
                      .priority = 10,
                      .core_id = 1},
  };
}

bool EspTimerCam::initialize_camera(const espp::Camera::Config &config) {
  logger_.info("Initializing camera (DVP)");
  bool started = false;
  if (!camera_) {
    camera_ = std::make_unique<espp::Camera>(config);
    started = camera_->start();
  } else if (camera_->is_running()) {
    // Idempotent, like the other initialize_* methods: keep the running
    // camera (its callback and configuration). stop_camera() first to change
    // them.
    logger_.warn("Camera already initialized");
    return true;
  } else {
    // stopped (or stopping): start afresh with this configuration
    started = camera_->start(config);
  }
  if (started) {
    // the sensor is mounted upside down on this board
    camera_->set_control(espp::Camera::Control::VFLIP, 1);
  }
  return started;
}

void EspTimerCam::stop_camera() {
  if (camera_) {
    camera_->stop();
  }
}
