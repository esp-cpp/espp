// Camera example.
//
// Streams frames from a MIPI-CSI camera sensor with espp::Camera and reports
// what arrives: the sensor, the frame size and format, the frame rate and a
// rough brightness figure. It then lists the image controls the pipeline
// implements, mirrors the image, and (CAMERA_EXAMPLE_TRY_ALL_FORMATS) restarts
// the camera in each pixel format the pipeline offers.
//
// The defaults suit the ESP32-P4 Function EV Board with its SC2336 camera
// module; set the pins and the sensor in menuconfig for another board.

#include <atomic>
#include <chrono>
#include <thread>

#include "sdkconfig.h"

#include "camera.hpp"
#include "i2c.hpp"
#include "logger.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Camera Example", .level = espp::Logger::Verbosity::INFO});
  logger.info("Starting camera example");

  //! [camera example]
  // The I2C bus the sensor's SCCB is on. On most boards it is shared with
  // other devices (touch, audio codec, ...), so the camera only adds its
  // sensor to the bus rather than owning it.
  espp::I2c i2c({
      .port = I2C_NUM_0,
      .sda_io_num = static_cast<gpio_num_t>(CONFIG_CAMERA_EXAMPLE_SCCB_SDA_GPIO),
      .scl_io_num = static_cast<gpio_num_t>(CONFIG_CAMERA_EXAMPLE_SCCB_SCL_GPIO),
      .sda_pullup_en = GPIO_PULLUP_ENABLE,
      .scl_pullup_en = GPIO_PULLUP_ENABLE,
  });

  // What the frame callback measured, read by the main task
  std::atomic<uint32_t> frames{0};
  std::atomic<uint32_t> mean{0};
  std::atomic<size_t> frame_size{0};

  espp::Camera camera({
      .sccb = {.bus = i2c.native_bus_handle(), .frequency_hz = CONFIG_CAMERA_EXAMPLE_SCCB_FREQ_HZ},
      .interface =
          espp::Camera::CsiConfig{
              .reset_pin = static_cast<gpio_num_t>(CONFIG_CAMERA_EXAMPLE_RESET_GPIO),
              .pwdn_pin = static_cast<gpio_num_t>(CONFIG_CAMERA_EXAMPLE_PWDN_GPIO),
          },
      .format = espp::Camera::PixelFormat::RGB565,
      .max_width = CONFIG_CAMERA_EXAMPLE_MAX_WIDTH,
      // Runs on the camera task for every frame; the data is only valid during
      // the call. Keep it short: sample the frame instead of processing it all.
      .on_frame =
          [&](const espp::Camera::Frame &frame) {
            uint32_t sum = 0;
            size_t samples = 0;
            for (size_t i = 0; i < frame.size; i += 997) {
              sum += frame.data[i];
              ++samples;
            }
            mean = samples ? sum / samples : 0;
            frame_size = frame.size;
            ++frames;
          },
      .log_level = espp::Logger::Verbosity::INFO,
  });

  if (!camera.start()) {
    logger.error("Could not start the camera; check the wiring and the sensor in menuconfig");
    return;
  }
  logger.info("{} camera: {}x{} {} (sensor mode {})", camera.device_name(), camera.width(),
              camera.height(), espp::Camera::to_string(camera.format()), camera.sensor_mode());
  //! [camera example]

  std::string formats;
  for (auto format : camera.supported_formats()) {
    formats +=
        std::string(formats.empty() ? "" : ", ") + std::string(espp::Camera::to_string(format));
  }
  logger.info("Pixel formats the pipeline offers: {}", formats);

  auto report = [&](std::chrono::seconds duration) {
    auto start_frames = frames.load();
    auto start = std::chrono::steady_clock::now();
    for (auto elapsed = 0s; elapsed < duration; elapsed += 1s) {
      std::this_thread::sleep_for(1s);
      float seconds =
          std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
      logger.info("{}x{} {}: {:.1f} fps, {} bytes per frame, mean sample {}", camera.width(),
                  camera.height(), espp::Camera::to_string(camera.format()),
                  (frames - start_frames) / seconds, frame_size.load(), mean.load());
    }
  };
  report(5s);

  // The image controls this pipeline implements
  using Control = espp::Camera::Control;
  const std::pair<Control, const char *> controls[] = {
      {Control::BRIGHTNESS, "brightness"}, {Control::CONTRAST, "contrast"},
      {Control::SATURATION, "saturation"}, {Control::HUE, "hue"},
      {Control::HFLIP, "hflip"},           {Control::VFLIP, "vflip"},
      {Control::EXPOSURE, "exposure"},     {Control::GAIN, "gain"},
  };
  for (const auto &[control, name] : controls) {
    if (auto range = camera.control_range(control)) {
      logger.info("Control {}: {} - {} (step {}, default {})", name, range->minimum, range->maximum,
                  range->step, range->default_value);
    } else {
      logger.info("Control {}: not available", name);
    }
  }
  // The ISP's controls can be read back (many sensor drivers cannot read
  // theirs: get_control() returns nullopt for those)
  if (auto contrast = camera.get_control(Control::CONTRAST)) {
    logger.info("Contrast is {}", *contrast);
  }
  if (camera.set_control(Control::HFLIP, 1)) {
    logger.info("Mirrored the image");
    report(2s);
    camera.set_control(Control::HFLIP, 0);
  }

#if CONFIG_CAMERA_EXAMPLE_TRY_ALL_FORMATS
  // Restart the camera in each pixel format the pipeline offers
  auto offered = camera.supported_formats();
  for (auto format : offered) {
    if (format == espp::Camera::PixelFormat::RGB565) {
      continue;
    }
    camera.stop();
    espp::Camera::Config config{
        .sccb = {.bus = i2c.native_bus_handle(),
                 .frequency_hz = CONFIG_CAMERA_EXAMPLE_SCCB_FREQ_HZ},
        .interface =
            espp::Camera::CsiConfig{
                .reset_pin = static_cast<gpio_num_t>(CONFIG_CAMERA_EXAMPLE_RESET_GPIO),
                .pwdn_pin = static_cast<gpio_num_t>(CONFIG_CAMERA_EXAMPLE_PWDN_GPIO),
            },
        .format = format,
        .max_width = CONFIG_CAMERA_EXAMPLE_MAX_WIDTH,
        .on_frame =
            [&](const espp::Camera::Frame &frame) {
              frame_size = frame.size;
              mean = frame.size ? frame.data[frame.size / 2] : 0;
              ++frames;
            },
        .log_level = espp::Logger::Verbosity::INFO,
    };
    if (!camera.start(config)) {
      logger.warn("Could not stream {}", espp::Camera::to_string(format));
      continue;
    }
    report(2s);
  }
#endif

  // A format that failed leaves the camera stopped: start it again with the
  // last configuration it accepted.
  if (!camera.is_running() && !camera.start()) {
    logger.error("Could not restart the camera");
  }
  logger.info("Camera example complete; {}",
              camera.is_running() ? "streaming continues" : "the camera is stopped");
  while (true) {
    std::this_thread::sleep_for(10s);
    logger.info("{} frames so far", camera.frame_count());
  }
}
