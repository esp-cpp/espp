// esp32-camera backend: parallel (DVP) sensors on the ESP32 / ESP32-S3.
#include "camera.hpp"

#include <algorithm>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <soc/soc_caps.h>

#include "esp_camera.h"

using namespace espp;

namespace {

// Longest the camera task waits for a frame before checking for a stop (as the
// V4L2 backend's DQBUF timeout)
constexpr auto FRAME_WAIT = std::chrono::milliseconds(100);

// The V4L2 code of each format, for Frame::fourcc (as on the ESP32-P4)
constexpr uint32_t fourcc(char a, char b, char c, char d) {
  return static_cast<uint32_t>(a) | (static_cast<uint32_t>(b) << 8) |
         (static_cast<uint32_t>(c) << 16) | (static_cast<uint32_t>(d) << 24);
}

// The esp32-camera format that delivers each PixelFormat. Its RGB565 is in
// the sensor's byte order (big-endian), and its YUV422 is Y0 U Y1 V.
std::optional<pixformat_t> pixformat_for(Camera::PixelFormat format) {
  using PF = Camera::PixelFormat;
  switch (format) {
  case PF::RGB565_BE:
    return PIXFORMAT_RGB565;
  case PF::YUV422_YUYV:
    return PIXFORMAT_YUV422;
  case PF::GREY:
    return PIXFORMAT_GRAYSCALE;
  case PF::JPEG:
    return PIXFORMAT_JPEG;
  default:
    return std::nullopt;
  }
}

uint32_t fourcc_for(Camera::PixelFormat format) {
  using PF = Camera::PixelFormat;
  switch (format) {
  case PF::RGB565_BE:
    return fourcc('R', 'G', 'B', 'R');
  case PF::YUV422_YUYV:
    return fourcc('Y', 'U', 'Y', 'V');
  case PF::GREY:
    return fourcc('G', 'R', 'E', 'Y');
  case PF::JPEG:
    return fourcc('J', 'P', 'E', 'G');
  default:
    return 0;
  }
}

// The I2C port of an initialized master bus: esp32-camera takes the bus by
// port number (it adds the sensor as a device on it).
int port_of(i2c_master_bus_handle_t bus) {
  for (int port = 0; port < static_cast<int>(SOC_HP_I2C_NUM); ++port) {
    i2c_master_bus_handle_t handle = nullptr;
    if (i2c_master_get_bus_handle(static_cast<i2c_port_num_t>(port), &handle) == ESP_OK &&
        handle == bus) {
      return port;
    }
  }
  return -1;
}

// The frame size for a width x height request, or the largest landscape size
// at most max_width wide when the request is 0 x 0 (not the square or portrait
// ones: 320 wide is QVGA 320x240, not 320x320).
std::optional<framesize_t> framesize_for(uint16_t width, uint16_t height, uint16_t max_width) {
  std::optional<framesize_t> best;
  for (int i = 0; i < FRAMESIZE_INVALID; ++i) {
    const auto &size = resolution[i];
    if (width != 0 && height != 0) {
      if (size.width == width && size.height == height) {
        return static_cast<framesize_t>(i);
      }
      continue;
    }
    if (size.width > max_width || size.height >= size.width) {
      continue;
    }
    if (!best || static_cast<uint32_t>(size.width) * size.height >
                     static_cast<uint32_t>(resolution[*best].width) * resolution[*best].height) {
      best = static_cast<framesize_t>(i);
    }
  }
  return best;
}

const camera_sensor_info_t *sensor_info(const sensor_t *sensor) {
  sensor_id_t id = sensor->id;
  return esp_camera_sensor_get_info(&id);
}

// esp32-camera leaves the XCLK (LEDC) and reset / power-down pins claimed when
// it deinitializes (also after a failed init): release them so the next start
// can configure them again.
void release_pins(const Camera::DvpConfig &dvp) {
  for (auto pin : {dvp.xclk_pin, dvp.reset_pin, dvp.pwdn_pin}) {
    if (pin != GPIO_NUM_NC) {
      gpio_reset_pin(pin);
    }
  }
}

// The range each sensor driver accepts for a control (they differ: the
// OV3660 / OV5640 take wider ones than the OV2640). For other sensors, the
// ranges esp32-camera documents in camera_status_t.
std::optional<Camera::ControlRange> range_for(uint16_t pid, Camera::Control control) {
  using C = Camera::Control;
  using R = Camera::ControlRange;
  const bool ov3660_5640 = pid == OV3660_PID || pid == OV5640_PID;
  switch (control) {
  case C::BRIGHTNESS:
    return ov3660_5640 ? R{-3, 3, 1, 0} : R{-2, 2, 1, 0};
  case C::CONTRAST:
    return ov3660_5640 ? R{-3, 3, 1, 0} : R{-2, 2, 1, 0};
  case C::SATURATION:
    return ov3660_5640 ? R{-4, 4, 1, 0} : R{-2, 2, 1, 0};
  case C::HFLIP:
  case C::VFLIP:
    return R{0, 1, 1, 0};
  case C::EXPOSURE:
    // the OV3660 / OV5640 clamp it to the frame length (VTS) of the mode
    return ov3660_5640 ? R{0, 0xFFFF, 1, 0} : R{0, 1200, 1, 0};
  case C::GAIN:
    return ov3660_5640 ? R{0, 64, 1, 0} : R{0, 30, 1, 0};
  case C::HUE:
    break;
  }
  return std::nullopt;
}

} // namespace

std::vector<Camera::PixelFormat> Camera::supported_formats() const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (!driver_initialized_) {
    return {};
  }
  std::vector<PixelFormat> formats{PixelFormat::RGB565_BE, PixelFormat::YUV422_YUYV,
                                   PixelFormat::GREY};
  const sensor_t *sensor = esp_camera_sensor_get();
  const auto *info = sensor ? sensor_info(sensor) : nullptr;
  if (info && info->support_jpeg) {
    formats.push_back(PixelFormat::JPEG);
  }
  return formats;
}

//////////////////////////////
//  Pipeline                //
//////////////////////////////

bool Camera::open_pipeline() {
  const auto *dvp = std::get_if<DvpConfig>(&config_.interface);
  if (!dvp) {
    logger_.error("Only DVP sensors (DvpConfig) are supported on this chip");
    return false;
  }
  const auto pixel_format = pixformat_for(config_.format);
  if (!pixel_format) {
    logger_.error("{} is not available from esp32-camera: use RGB565_BE, YUV422_YUYV, GREY or "
                  "JPEG",
                  to_string(config_.format));
    return false;
  }
  const auto frame_size = framesize_for(config_.width, config_.height, config_.max_width);
  if (!frame_size) {
    if (config_.width != 0 && config_.height != 0) {
      logger_.error("{}x{} is not one of esp32-camera's frame sizes", config_.width,
                    config_.height);
    } else {
      logger_.error("No esp32-camera frame size is at most {} wide", config_.max_width);
    }
    return false;
  }
  const int port = port_of(config_.sccb.bus);
  if (port < 0) {
    logger_.error("Config::sccb.bus is not an initialized I2C master bus");
    return false;
  }

  camera_config_t camera_config = {};
  camera_config.pin_pwdn = dvp->pwdn_pin;
  camera_config.pin_reset = dvp->reset_pin;
  camera_config.pin_xclk = dvp->xclk_pin;
  // esp32-camera adds the sensor to the existing bus on this port
  camera_config.pin_sccb_sda = -1;
  camera_config.pin_sccb_scl = -1;
  camera_config.sccb_i2c_port = port;
  camera_config.pin_d0 = dvp->data_pins[0];
  camera_config.pin_d1 = dvp->data_pins[1];
  camera_config.pin_d2 = dvp->data_pins[2];
  camera_config.pin_d3 = dvp->data_pins[3];
  camera_config.pin_d4 = dvp->data_pins[4];
  camera_config.pin_d5 = dvp->data_pins[5];
  camera_config.pin_d6 = dvp->data_pins[6];
  camera_config.pin_d7 = dvp->data_pins[7];
  camera_config.pin_vsync = dvp->vsync_pin;
  camera_config.pin_href = dvp->href_pin;
  camera_config.pin_pclk = dvp->pclk_pin;
  camera_config.xclk_freq_hz = static_cast<int>(dvp->xclk_frequency_hz);
  camera_config.ledc_timer = static_cast<ledc_timer_t>(dvp->xclk_ledc_timer);
  camera_config.ledc_channel = static_cast<ledc_channel_t>(dvp->xclk_ledc_channel);
  camera_config.pixel_format = *pixel_format;
  camera_config.frame_size = *frame_size;
  camera_config.jpeg_quality = std::min<int>(dvp->jpeg_quality, 63);
  camera_config.fb_count = config_.buffer_count;
#if CONFIG_SPIRAM
  camera_config.fb_location = CAMERA_FB_IN_PSRAM;
#if CONFIG_IDF_TARGET_ESP32S3
  // Let the DMA write the frames into PSRAM directly: copying uncompressed
  // frames out of the DMA buffers with the CPU cannot keep up (the driver then
  // drops every frame, "EV-VSYNC-OVF"). JPEG ignores the setting. Before
  // esp_camera_init() this only sets the mode init uses (and reports
  // ESP_ERR_INVALID_STATE).
  esp_camera_set_psram_mode(true);
#endif
#else
  camera_config.fb_location = CAMERA_FB_IN_DRAM;
#endif
  // With more than one buffer, always hand out the newest frame
  camera_config.grab_mode = config_.buffer_count > 1 ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&camera_config);
  if (err != ESP_OK) {
    // (esp_camera_init() deinitializes the driver itself when it fails, e.g.
    // ESP_ERR_NOT_SUPPORTED for JPEG from a sensor that does not encode it)
    logger_.error("esp_camera_init failed: {}; is the sensor connected and supported, and the "
                  "format available from it?",
                  esp_err_to_name(err));
    release_pins(*dvp);
    return false;
  }

  std::lock_guard<std::mutex> lock(io_mutex_);
  driver_initialized_ = true;
  sensor_t *sensor = esp_camera_sensor_get();
  if (!sensor) {
    logger_.error("esp32-camera found no sensor");
    return false;
  }
  // the sensor's mounting, before the first frame
  if ((dvp->hmirror && (!sensor->set_hmirror || sensor->set_hmirror(sensor, 1) != 0)) ||
      (dvp->vflip && (!sensor->set_vflip || sensor->set_vflip(sensor, 1) != 0))) {
    logger_.error("Could not set the sensor's mirror / flip (DvpConfig::hmirror / vflip)");
    return false;
  }
  // The driver lowers a frame size larger than the sensor's maximum: report
  // what it chose.
  const framesize_t chosen = sensor->status.framesize;
  const auto &size = resolution[chosen < FRAMESIZE_INVALID ? chosen : *frame_size];
  width_ = size.width;
  height_ = size.height;
  fourcc_ = fourcc_for(config_.format);
  buffer_count_ = config_.buffer_count;
  const camera_sensor_info_t *info = sensor_info(sensor);
  device_name_ = "DVP";
  sensor_mode_ = fmt::format("{} {}x{}", info ? info->name : "sensor", size.width, size.height);
  last_frame_time_ = std::chrono::steady_clock::now();
  stall_warned_ = false;
  return true;
}

void Camera::close_backend() {
  // called with io_mutex_ held, by teardown_pipeline(); no frame buffer is
  // held here (the camera task returns each one before it tears down)
  if (driver_initialized_) {
    esp_camera_deinit();
    driver_initialized_ = false;
    if (const auto *dvp = std::get_if<DvpConfig>(&config_.interface)) {
      release_pins(*dvp);
    }
  }
  fourcc_ = 0;
  buffer_count_ = 0;
}

//////////////////////////////
//  Capture task            //
//////////////////////////////

bool Camera::capture_frame() {
  // The pipeline is only torn down by this task itself or after it has been
  // joined. esp_camera_fb_get() would wait up to 4 s (the driver's fixed
  // timeout) for a frame: wait for one here for at most FRAME_WAIT
  // instead, so a stop is seen promptly even when no frames come.
  const auto deadline = std::chrono::steady_clock::now() + FRAME_WAIT;
  while (!esp_camera_available_frames()) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      if (!stall_warned_ && now - last_frame_time_ > std::chrono::seconds(2)) {
        logger_.warn("No frame from the camera for 2 s");
        stall_warned_ = true;
      }
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    return false;
  }
  last_frame_time_ = std::chrono::steady_clock::now();
  stall_warned_ = false;
  const uint8_t bits = bits_per_pixel(config_.format);
  Frame frame{
      .data = fb->buf,
      .size = fb->len,
      .width = static_cast<uint16_t>(fb->width),
      .height = static_cast<uint16_t>(fb->height),
      .stride = bits ? static_cast<uint32_t>(fb->width) * bits / 8 : 0,
      .format = config_.format,
      .fourcc = fourcc_,
      .sequence = frame_count_.load(),
      .timestamp_us = static_cast<uint64_t>(esp_timer_get_time()),
  };
  ++frame_count_;
  config_.on_frame(frame);
  // Give the buffer back before a deferred stop tears the driver down
  esp_camera_fb_return(fb);
  if (stop_requested_) {
    stop_from_task();
    return true;
  }
  return false;
}

//////////////////////////////
//  Controls                //
//////////////////////////////

bool Camera::set_control(Control control, int32_t value) {
  std::lock_guard<std::mutex> lock(io_mutex_);
  sensor_t *sensor = driver_initialized_ ? esp_camera_sensor_get() : nullptr;
  if (!sensor) {
    return false;
  }
  int result = -1;
  switch (control) {
  case Control::BRIGHTNESS:
    result = sensor->set_brightness ? sensor->set_brightness(sensor, value) : -1;
    break;
  case Control::CONTRAST:
    result = sensor->set_contrast ? sensor->set_contrast(sensor, value) : -1;
    break;
  case Control::SATURATION:
    result = sensor->set_saturation ? sensor->set_saturation(sensor, value) : -1;
    break;
  case Control::HFLIP:
    result = sensor->set_hmirror ? sensor->set_hmirror(sensor, value) : -1;
    break;
  case Control::VFLIP:
    result = sensor->set_vflip ? sensor->set_vflip(sensor, value) : -1;
    break;
  case Control::EXPOSURE:
    // a manual exposure: turn the automatic exposure off first (and back on
    // if the value is not accepted)
    if (sensor->set_exposure_ctrl && sensor->set_aec_value &&
        sensor->set_exposure_ctrl(sensor, 0) == 0) {
      result = sensor->set_aec_value(sensor, value);
      if (result != 0) {
        sensor->set_exposure_ctrl(sensor, 1);
      }
    }
    break;
  case Control::GAIN:
    // a manual gain: turn the automatic gain off first (and back on if the
    // value is not accepted)
    if (sensor->set_gain_ctrl && sensor->set_agc_gain && sensor->set_gain_ctrl(sensor, 0) == 0) {
      result = sensor->set_agc_gain(sensor, value);
      if (result != 0) {
        sensor->set_gain_ctrl(sensor, 1);
      }
    }
    break;
  case Control::HUE:
    break;
  }
  if (result != 0) {
    logger_.warn("Could not set control {} to {}", static_cast<int>(control), value);
    return false;
  }
  return true;
}

std::optional<int32_t> Camera::get_control(Control control) const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  const sensor_t *sensor = driver_initialized_ ? esp_camera_sensor_get() : nullptr;
  if (!sensor) {
    return std::nullopt;
  }
  // the values the driver last set (it keeps them in its status)
  const auto &status = sensor->status;
  switch (control) {
  case Control::BRIGHTNESS:
    return status.brightness;
  case Control::CONTRAST:
    return status.contrast;
  case Control::SATURATION:
    return status.saturation;
  case Control::HFLIP:
    return status.hmirror;
  case Control::VFLIP:
    return status.vflip;
  case Control::EXPOSURE:
    return status.aec_value;
  case Control::GAIN:
    return status.agc_gain;
  case Control::HUE:
    break;
  }
  return std::nullopt;
}

std::optional<Camera::ControlRange> Camera::control_range(Control control) const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  const sensor_t *sensor = driver_initialized_ ? esp_camera_sensor_get() : nullptr;
  if (!sensor) {
    return std::nullopt;
  }
  // only the controls this sensor's driver has a setter for (some drivers fill
  // in a stub that always fails: set_control() then reports the failure)
  bool settable = false;
  switch (control) {
  case Control::BRIGHTNESS:
    settable = sensor->set_brightness != nullptr;
    break;
  case Control::CONTRAST:
    settable = sensor->set_contrast != nullptr;
    break;
  case Control::SATURATION:
    settable = sensor->set_saturation != nullptr;
    break;
  case Control::HFLIP:
    settable = sensor->set_hmirror != nullptr;
    break;
  case Control::VFLIP:
    settable = sensor->set_vflip != nullptr;
    break;
  case Control::EXPOSURE:
    settable = sensor->set_aec_value != nullptr && sensor->set_exposure_ctrl != nullptr;
    break;
  case Control::GAIN:
    settable = sensor->set_agc_gain != nullptr && sensor->set_gain_ctrl != nullptr;
    break;
  case Control::HUE:
    break;
  }
  if (!settable) {
    return std::nullopt;
  }
  return range_for(sensor->id.PID, control);
}
