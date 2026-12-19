#include "camera.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <span>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "linux/videodev2.h"

#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_video_ioctl.h"

using namespace espp;

namespace {

// esp_video keeps one global capture pipeline (esp_video_init() /
// esp_video_deinit()), so only one Camera may run it at a time.
std::atomic<Camera *> g_active_camera{nullptr};

// The V4L2 formats that deliver each PixelFormat, in order of preference. RAW
// comes in the sensor's Bayer order, so any of the four is a match.
std::span<const uint32_t> fourccs_for(Camera::PixelFormat format) {
  using PF = Camera::PixelFormat;
  static constexpr uint32_t rgb565[] = {V4L2_PIX_FMT_RGB565};
  static constexpr uint32_t rgb565_be[] = {V4L2_PIX_FMT_RGB565X};
  static constexpr uint32_t rgb888[] = {V4L2_PIX_FMT_RGB24};
  static constexpr uint32_t uyvy[] = {V4L2_PIX_FMT_UYVY};
  static constexpr uint32_t yuyv[] = {V4L2_PIX_FMT_YUYV};
  static constexpr uint32_t yuv420[] = {V4L2_PIX_FMT_YUV420};
  static constexpr uint32_t grey[] = {V4L2_PIX_FMT_GREY};
  static constexpr uint32_t raw8[] = {V4L2_PIX_FMT_SBGGR8, V4L2_PIX_FMT_SGBRG8, V4L2_PIX_FMT_SGRBG8,
                                      V4L2_PIX_FMT_SRGGB8};
  static constexpr uint32_t raw10[] = {V4L2_PIX_FMT_SBGGR10, V4L2_PIX_FMT_SGBRG10,
                                       V4L2_PIX_FMT_SGRBG10, V4L2_PIX_FMT_SRGGB10};
  static constexpr uint32_t raw12[] = {V4L2_PIX_FMT_SBGGR12, V4L2_PIX_FMT_SGBRG12,
                                       V4L2_PIX_FMT_SGRBG12, V4L2_PIX_FMT_SRGGB12};
  static constexpr uint32_t jpeg[] = {V4L2_PIX_FMT_JPEG};
  switch (format) {
  case PF::RGB565:
    return rgb565;
  case PF::RGB565_BE:
    return rgb565_be;
  case PF::RGB888:
    return rgb888;
  case PF::YUV422_UYVY:
    return uyvy;
  case PF::YUV422_YUYV:
    return yuyv;
  case PF::YUV420:
    return yuv420;
  case PF::GREY:
    return grey;
  case PF::RAW8:
    return raw8;
  case PF::RAW10:
    return raw10;
  case PF::RAW12:
    return raw12;
  case PF::JPEG:
    return jpeg;
  }
  return {};
}

std::optional<Camera::PixelFormat> format_for(uint32_t fourcc) {
  using PF = Camera::PixelFormat;
  for (auto format : {PF::RGB565, PF::RGB565_BE, PF::RGB888, PF::YUV422_UYVY, PF::YUV422_YUYV,
                      PF::YUV420, PF::GREY, PF::RAW8, PF::RAW10, PF::RAW12, PF::JPEG}) {
    auto fourccs = fourccs_for(format);
    if (std::find(fourccs.begin(), fourccs.end(), fourcc) != fourccs.end()) {
      return format;
    }
  }
  return std::nullopt;
}

std::string fourcc_to_string(uint32_t fourcc) {
  std::string s(4, ' ');
  for (int i = 0; i < 4; ++i) {
    char c = static_cast<char>((fourcc >> (8 * i)) & 0xFF);
    s[i] = (c >= 0x20 && c < 0x7F) ? c : '?';
  }
  return s;
}

uint32_t control_id(Camera::Control control) {
  using C = Camera::Control;
  switch (control) {
  case C::BRIGHTNESS:
    return V4L2_CID_BRIGHTNESS;
  case C::CONTRAST:
    return V4L2_CID_CONTRAST;
  case C::SATURATION:
    return V4L2_CID_SATURATION;
  case C::HUE:
    return V4L2_CID_HUE;
  case C::HFLIP:
    return V4L2_CID_HFLIP;
  case C::VFLIP:
    return V4L2_CID_VFLIP;
  case C::EXPOSURE:
    return V4L2_CID_EXPOSURE_ABSOLUTE;
  case C::GAIN:
    return V4L2_CID_GAIN;
  }
  return 0;
}

// Image-quality controls are implemented by the ISP (its own V4L2 device); the
// sensor controls by the capture device.
bool is_isp_control(Camera::Control control) {
  using C = Camera::Control;
  return control == C::BRIGHTNESS || control == C::CONTRAST || control == C::SATURATION ||
         control == C::HUE;
}

} // namespace

Camera::Camera(const Config &config)
    : BaseComponent("Camera", config.log_level)
    , config_(config) {}

Camera::~Camera() { stop(); }

std::string_view Camera::to_string(PixelFormat format) {
  switch (format) {
  case PixelFormat::RGB565:
    return "RGB565";
  case PixelFormat::RGB565_BE:
    return "RGB565_BE";
  case PixelFormat::RGB888:
    return "RGB888";
  case PixelFormat::YUV422_UYVY:
    return "YUV422_UYVY";
  case PixelFormat::YUV422_YUYV:
    return "YUV422_YUYV";
  case PixelFormat::YUV420:
    return "YUV420";
  case PixelFormat::GREY:
    return "GREY";
  case PixelFormat::RAW8:
    return "RAW8";
  case PixelFormat::RAW10:
    return "RAW10";
  case PixelFormat::RAW12:
    return "RAW12";
  case PixelFormat::JPEG:
    return "JPEG";
  }
  return "UNKNOWN";
}

uint8_t Camera::bits_per_pixel(PixelFormat format) {
  switch (format) {
  case PixelFormat::RGB565:
  case PixelFormat::RGB565_BE:
  case PixelFormat::YUV422_UYVY:
  case PixelFormat::YUV422_YUYV:
    return 16;
  case PixelFormat::RGB888:
    return 24;
  case PixelFormat::YUV420:
    return 12;
  case PixelFormat::GREY:
  case PixelFormat::RAW8:
    return 8;
  case PixelFormat::RAW10:
    return 10;
  case PixelFormat::RAW12:
    return 12;
  case PixelFormat::JPEG:
    return 0;
  }
  return 0;
}

//////////////////////////////
//  Lifecycle               //
//////////////////////////////

bool Camera::is_camera_task() const {
  auto id = task_id_.load();
  return id != Task::task_id_t{} && Task::get_current_id() == id;
}

bool Camera::start() { return start_impl(nullptr); }

bool Camera::start(const Config &config) { return start_impl(&config); }

bool Camera::start_impl(const Config *new_config) {
  if (is_camera_task()) {
    // From the frame callback: the lifecycle mutex may be held by a stop() /
    // start() in another task that is joining this very task, so do not take
    // it. The camera is necessarily running (or stopping) here.
    if (stop_requested_) {
      logger_.error("Cannot restart the camera from its frame callback after stop(); call "
                    "start() from another task");
      return false;
    }
    if (new_config) {
      logger_.error("Cannot reconfigure a running camera; stop() it first");
      return false;
    }
    return true;
  }
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (!settle_pending_stop()) {
    return false;
  }
  if (initialized_) {
    if (new_config) {
      logger_.error("Cannot reconfigure a running camera; stop() it first");
      return false;
    }
    logger_.debug("Camera already running");
    return true;
  }
  if (!new_config) {
    return start_locked();
  }
  // A failed start keeps the previous configuration, so that a later start()
  // still uses the last one that was accepted.
  Config previous = std::move(config_);
  config_ = *new_config;
  logger_.set_verbosity(config_.log_level);
  if (start_locked()) {
    return true;
  }
  config_ = std::move(previous);
  logger_.set_verbosity(config_.log_level);
  return false;
}

bool Camera::settle_pending_stop() {
  // A stop() from the frame callback, or a capture error, makes the camera
  // task tear the pipeline down itself and exit. Wait for that before looking
  // at (or replacing) the state: stop() joins a task that is still running,
  // and reset() (via ~Task) one that has already returned.
  if (!stop_requested_) {
    return true;
  }
  if (task_) {
    task_->stop();
    task_.reset();
  }
  task_id_ = Task::task_id_t{};
  teardown_pipeline(); // normally already done by the task; idempotent
  stop_requested_ = false;
  return true;
}

bool Camera::start_locked() {
  if (!config_.on_frame) {
    logger_.error("Config::on_frame is required");
    return false;
  }
  if (config_.sccb.bus == nullptr) {
    logger_.error("Config::sccb.bus is required (the I2C bus the sensor is on)");
    return false;
  }
  if (config_.buffer_count < 1 || config_.buffer_count > MAX_BUFFERS) {
    logger_.error("Config::buffer_count must be 1 - {}, not {}", MAX_BUFFERS, config_.buffer_count);
    return false;
  }
  Camera *expected = nullptr;
  if (!g_active_camera.compare_exchange_strong(expected, this)) {
    logger_.error("Another Camera is running; only one can use the capture pipeline at a time");
    return false;
  }

  if (config_.reset) {
    if (!config_.reset(true)) {
      logger_.error("Could not assert the sensor reset");
      g_active_camera = nullptr;
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    if (!config_.reset(false)) {
      logger_.error("Could not release the sensor reset");
      g_active_camera = nullptr;
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }

  frame_count_ = 0;
  oversize_frames_ = 0;
  if (!open_pipeline()) {
    teardown_pipeline(); // also releases g_active_camera
    return false;
  }

  // Compose the log line now: once the task runs, a stop() from the first
  // frame callback (or a capture error) clears these fields on that task.
  const std::string streaming = fmt::format(
      "Camera streaming: {} {}x{} {} ({} buffers; sensor mode {})", device_name_, width_.load(),
      height_.load(), to_string(config_.format), buffer_count_, sensor_mode_);

  using namespace std::placeholders;
  task_ = Task::make_unique({
      .callback = std::bind(&Camera::task_callback, this, _1, _2, _3),
      .task_config = config_.task_config,
  });
  // Publish the running state BEFORE the task starts: a stop() from the very
  // first frame callback (or a capture error) tears the pipeline down on the
  // task, clearing it - an assignment after start() could overwrite that.
  initialized_ = true;
  if (!task_->start()) {
    logger_.error("Could not start the camera task");
    task_.reset();
    teardown_pipeline();
    return false;
  }
  logger_.info("{}", streaming);
  return true;
}

void Camera::stop() {
  if (is_camera_task()) {
    // From the frame callback. The task cannot join itself, and the frame
    // (and the callback) must stay valid until the callback returns, so only
    // mark the stop: task_callback() tears the pipeline down right after the
    // callback returns and exits the task, which the next start() / stop()
    // from another task reaps.
    stop_requested_ = true;
    return;
  }
  std::lock_guard<std::mutex> lock(lifecycle_mutex_);
  if (task_) {
    // joins the task, also one that is tearing the pipeline down itself
    task_->stop();
    task_.reset();
  }
  task_id_ = Task::task_id_t{};
  teardown_pipeline();
  stop_requested_ = false;
}

void Camera::stop_from_task() {
  // Mark the stop pending BEFORE tearing down, so that a start() / stop() in
  // another task waits for this task to exit instead of acting on the state
  // being torn down. It stays set until that call has reaped the task.
  stop_requested_ = true;
  teardown_pipeline();
  // This task returns right after this and exits: forget its id, so a task
  // created later at the same address is not taken for the camera task.
  task_id_ = Task::task_id_t{};
}

bool Camera::is_running() const { return initialized_ && !stop_requested_; }

uint16_t Camera::width() const { return width_; }

uint16_t Camera::height() const { return height_; }

Camera::PixelFormat Camera::format() const { return config_.format; }

std::string Camera::device_name() const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  return device_name_;
}

std::string Camera::sensor_mode() const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  return sensor_mode_;
}

uint32_t Camera::frame_count() const { return frame_count_; }

std::vector<Camera::PixelFormat> Camera::supported_formats() const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  std::vector<PixelFormat> formats;
  for (auto fourcc : device_fourccs_) {
    auto format = format_for(fourcc);
    if (format && std::find(formats.begin(), formats.end(), *format) == formats.end()) {
      formats.push_back(*format);
    }
  }
  return formats;
}

//////////////////////////////
//  Pipeline                //
//////////////////////////////

bool Camera::open_pipeline() {
  const char *device = nullptr;
  bool ok = std::visit(
      [&](const auto &interface) -> bool {
        using T = std::decay_t<decltype(interface)>;
        if constexpr (std::is_same_v<T, CsiConfig>) {
#if CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE
          // Hand esp_video the existing bus (init_sccb = false): the sensor is
          // added as a device on it instead of a second master being created
          // on the same pins.
          esp_video_init_csi_config_t csi_config = {};
          csi_config.sccb_config.init_sccb = false;
          csi_config.sccb_config.i2c_handle = config_.sccb.bus;
          csi_config.sccb_config.freq = config_.sccb.frequency_hz;
          csi_config.reset_pin = interface.reset_pin;
          csi_config.pwdn_pin = interface.pwdn_pin;
          csi_config.dont_init_ldo = !interface.init_ldo;
          esp_video_init_config_t video_config = {};
          video_config.csi = &csi_config;
          esp_err_t err = esp_video_init(&video_config);
          if (err != ESP_OK) {
            logger_.error("esp_video_init (MIPI-CSI) failed: {}; is a supported sensor enabled "
                          "in menuconfig and connected?",
                          esp_err_to_name(err));
            return false;
          }
          video_initialized_ = true;
          device = ESP_VIDEO_MIPI_CSI_DEVICE_NAME;
          return true;
#else
          (void)interface;
          logger_.error("MIPI-CSI capture is not enabled: set "
                        "CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE=y");
          return false;
#endif
        }
        return false;
      },
      config_.interface);
  if (!ok) {
    return false;
  }

  std::lock_guard<std::mutex> lock(io_mutex_);
  // Non-blocking, so the task observes a stop request while no frame is ready.
  fd_ = open(device, O_RDWR | O_NONBLOCK);
  if (fd_ < 0) {
    logger_.error("Could not open {} (errno {}: {})", device, errno, strerror(errno));
    return false;
  }

  struct v4l2_capability capability = {};
  if (ioctl(fd_, VIDIOC_QUERYCAP, &capability) != 0) {
    logger_.error("VIDIOC_QUERYCAP failed (errno {}: {})", errno, strerror(errno));
    return false;
  }
  device_name_.assign(
      reinterpret_cast<const char *>(capability.card),
      strnlen(reinterpret_cast<const char *>(capability.card), sizeof(capability.card)));

  uint32_t fourcc = 0;
  if (!choose_fourcc(fourcc)) {
    return false;
  }
  uint32_t want_width = 0, want_height = 0;
  if (!choose_frame_size(fourcc, want_width, want_height)) {
    return false;
  }

  struct v4l2_format format = {};
  format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  format.fmt.pix.width = want_width;
  format.fmt.pix.height = want_height;
  format.fmt.pix.pixelformat = fourcc;
  if (ioctl(fd_, VIDIOC_S_FMT, &format) != 0) {
    logger_.error("VIDIOC_S_FMT ({} {}x{}) failed (errno {}: {})", fourcc_to_string(fourcc),
                  want_width, want_height, errno, strerror(errno));
    return false;
  }
  // S_FMT may "succeed" after adjusting the request, including the pixel
  // format: frames must never be delivered labelled with the wrong format.
  if (format.fmt.pix.pixelformat != fourcc) {
    logger_.error("The driver chose format {} instead of the requested {}",
                  fourcc_to_string(format.fmt.pix.pixelformat), fourcc_to_string(fourcc));
    return false;
  }
  fourcc_ = fourcc;
  width_ = static_cast<uint16_t>(format.fmt.pix.width);
  height_ = static_cast<uint16_t>(format.fmt.pix.height);
  stride_ = format.fmt.pix.bytesperline;
  image_size_ = format.fmt.pix.sizeimage;
  if (image_size_ == 0) {
    image_size_ = static_cast<uint32_t>(width_) * height_ * bits_per_pixel(config_.format) / 8;
  }
  // The sensor's native mode behind it (e.g. RAW10 at 30 fps): informational
  esp_cam_sensor_format_t sensor_format = {};
  if (ioctl(fd_, VIDIOC_G_SENSOR_FMT, &sensor_format) == 0 && sensor_format.name) {
    sensor_mode_ = sensor_format.name;
  }
  logger_.debug("Format {} ({}) {}x{}, {} bytes per line, {} bytes per frame",
                to_string(config_.format), fourcc_to_string(fourcc_), width_.load(), height_.load(),
                stride_, image_size_);

  // Request and map the capture buffers. REQBUFS may grant fewer than asked.
  struct v4l2_requestbuffers request = {};
  request.count = config_.buffer_count;
  request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  request.memory = V4L2_MEMORY_MMAP;
  if (ioctl(fd_, VIDIOC_REQBUFS, &request) != 0) {
    logger_.error("VIDIOC_REQBUFS failed (errno {}: {})", errno, strerror(errno));
    return false;
  }
  if (request.count < 1) {
    logger_.error("VIDIOC_REQBUFS allocated no buffers");
    return false;
  }
  if (request.count < config_.buffer_count) {
    logger_.warn("Only {} of the {} requested capture buffers were allocated", request.count,
                 config_.buffer_count);
  }
  buffer_count_ = static_cast<uint8_t>(std::min<uint32_t>(request.count, MAX_BUFFERS));
  for (uint8_t i = 0; i < buffer_count_; ++i) {
    struct v4l2_buffer buffer = {};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = i;
    if (ioctl(fd_, VIDIOC_QUERYBUF, &buffer) != 0) {
      logger_.error("VIDIOC_QUERYBUF {} failed (errno {}: {})", i, errno, strerror(errno));
      return false;
    }
    void *mapping =
        mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buffer.m.offset);
    if (mapping == MAP_FAILED) {
      logger_.error("mmap of capture buffer {} failed (errno {}: {})", i, errno, strerror(errno));
      return false;
    }
    buffers_[i] = mapping;
    buffer_sizes_[i] = buffer.length;
    if (ioctl(fd_, VIDIOC_QBUF, &buffer) != 0) {
      logger_.error("VIDIOC_QBUF {} failed (errno {}: {})", i, errno, strerror(errno));
      return false;
    }
  }

  // esp_video ignores O_NONBLOCK: DQBUF blocks until a frame arrives (forever
  // by default). Bound the wait so the camera task notices a stop request
  // (and a stalled sensor) without depending on frames arriving.
  struct timeval timeout = {
      .tv_sec = 0,
      .tv_usec = DQBUF_TIMEOUT_MS * 1000,
  };
  if (ioctl(fd_, VIDIOC_S_DQBUF_TIMEOUT, &timeout) != 0) {
    logger_.error("VIDIOC_S_DQBUF_TIMEOUT failed (errno {}: {})", errno, strerror(errno));
    return false;
  }

  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd_, VIDIOC_STREAMON, &type) != 0) {
    logger_.error("VIDIOC_STREAMON failed (errno {}: {})", errno, strerror(errno));
    return false;
  }
  last_frame_time_ = std::chrono::steady_clock::now();
  stall_warned_ = false;
  return true;
}

bool Camera::choose_fourcc(uint32_t &fourcc) {
  // What the device offers (with the ISP, its output formats as well as the
  // sensor's RAW format)
  device_fourccs_.clear();
  struct v4l2_fmtdesc description = {};
  description.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  for (description.index = 0; ioctl(fd_, VIDIOC_ENUM_FMT, &description) == 0; ++description.index) {
    device_fourccs_.push_back(description.pixelformat);
  }
  const auto wanted = fourccs_for(config_.format);
  if (device_fourccs_.empty()) {
    // The driver does not enumerate: ask for the first match and let S_FMT
    // say whether it is possible.
    fourcc = wanted.front();
    return true;
  }
  for (auto candidate : wanted) {
    if (std::find(device_fourccs_.begin(), device_fourccs_.end(), candidate) !=
        device_fourccs_.end()) {
      fourcc = candidate;
      return true;
    }
  }
  std::string offered;
  for (auto available : device_fourccs_) {
    auto format = format_for(available);
    offered += (offered.empty() ? "" : ", ") + std::string(format ? to_string(*format) : "?") +
               " (" + fourcc_to_string(available) + ")";
  }
  logger_.error("{} does not offer {}; it offers: {}", device_name_, to_string(config_.format),
                offered);
  return false;
}

bool Camera::choose_frame_size(uint32_t fourcc, uint32_t &width, uint32_t &height) {
  if (config_.width != 0 && config_.height != 0) {
    width = config_.width;
    height = config_.height;
    return true;
  }
  // The largest discrete size in this format that fits max_width
  uint32_t best_width = 0, best_height = 0;
  struct v4l2_frmsizeenum size = {};
  size.pixel_format = fourcc;
  for (size.index = 0; ioctl(fd_, VIDIOC_ENUM_FRAMESIZES, &size) == 0; ++size.index) {
    if (size.type != V4L2_FRMSIZE_TYPE_DISCRETE) {
      break;
    }
    uint32_t w = size.discrete.width;
    uint32_t h = size.discrete.height;
    if (w <= config_.max_width && (w * h > best_width * best_height)) {
      best_width = w;
      best_height = h;
    }
  }
  if (best_width == 0) {
    // Nothing enumerated (or nothing narrow enough): keep the current size.
    struct v4l2_format current = {};
    current.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd_, VIDIOC_G_FMT, &current) != 0) {
      logger_.error("VIDIOC_G_FMT failed (errno {}: {})", errno, strerror(errno));
      return false;
    }
    best_width = current.fmt.pix.width;
    best_height = current.fmt.pix.height;
  }
  width = best_width;
  height = best_height;
  return true;
}

void Camera::teardown_pipeline() {
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ >= 0) {
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(fd_, VIDIOC_STREAMOFF, &type);
  }
  for (uint8_t i = 0; i < MAX_BUFFERS; ++i) {
    if (buffers_[i]) {
      munmap(buffers_[i], buffer_sizes_[i]);
      buffers_[i] = nullptr;
      buffer_sizes_[i] = 0;
    }
  }
  if (isp_fd_ >= 0) {
    close(isp_fd_);
    isp_fd_ = -1;
  }
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
  if (video_initialized_) {
    esp_video_deinit();
    video_initialized_ = false;
  }
  buffer_count_ = 0;
  width_ = 0;
  height_ = 0;
  stride_ = 0;
  image_size_ = 0;
  fourcc_ = 0;
  device_name_.clear();
  sensor_mode_.clear();
  device_fourccs_.clear();
  initialized_ = false;
  Camera *self = this;
  g_active_camera.compare_exchange_strong(self, nullptr);
}

//////////////////////////////
//  Capture task            //
//////////////////////////////

bool Camera::task_callback(std::mutex &m, std::condition_variable &cv, bool &task_notified) {
  if (task_id_.load() == Task::task_id_t{}) {
    task_id_ = Task::get_current_id();
  }
  // The pipeline is only torn down by this task itself or after it has been
  // joined, so the capture ioctls here need no lock. DQBUF waits at most
  // DQBUF_TIMEOUT_MS for a frame (esp_video ignores O_NONBLOCK), so a stop
  // request is seen promptly even when no frames arrive.
  struct v4l2_buffer buffer = {};
  buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buffer.memory = V4L2_MEMORY_MMAP;
  int result = ioctl(fd_, VIDIOC_DQBUF, &buffer);
  int error = errno;
  if (result == 0 && (buffer.flags & V4L2_BUF_FLAG_ERROR)) {
    // A frame the pipeline marked as bad (e.g. no payload): give the buffer
    // back without delivering it.
    logger_.debug("Dropping capture buffer {} flagged as an error", buffer.index);
    if (buffer.index < buffer_count_ && ioctl(fd_, VIDIOC_QBUF, &buffer) == 0) {
      result = -1;
      error = EAGAIN;
    } else {
      logger_.error("Could not requeue an errored capture buffer; stopping the camera");
      stop_from_task();
      return true;
    }
  }
  if (result == 0) {
    last_frame_time_ = std::chrono::steady_clock::now();
    stall_warned_ = false;
    // The index indexes the mappings: one past what REQBUFS granted means the
    // driver and our bookkeeping disagree, and there is nothing valid to hand
    // out or requeue.
    if (buffer.index >= buffer_count_ || buffers_[buffer.index] == nullptr) {
      logger_.error("The driver returned capture buffer {} of {}; stopping the camera",
                    buffer.index, buffer_count_);
      stop_from_task();
      return true;
    }
    // The driver's payload size, else the format's frame size - never more
    // than the mapping.
    size_t size = buffer.bytesused ? buffer.bytesused : image_size_;
    if (size > buffer_sizes_[buffer.index]) {
      if ((oversize_frames_++ % 100) == 0) {
        logger_.warn("Frame of {} bytes exceeds its {}-byte buffer; truncated ({} so far)", size,
                     buffer_sizes_[buffer.index], oversize_frames_);
      }
      size = buffer_sizes_[buffer.index];
    }
    Frame frame{
        .data = static_cast<const uint8_t *>(buffers_[buffer.index]),
        .size = size,
        .width = width_,
        .height = height_,
        .stride = stride_,
        .format = config_.format,
        .fourcc = fourcc_,
        // esp_video fills in neither the sequence nor the timestamp: count
        // the frames here, and stamp them when they are received
        .sequence = frame_count_.load(),
        .timestamp_us = static_cast<uint64_t>(esp_timer_get_time()),
    };
    ++frame_count_;
    config_.on_frame(frame);
    // A stop() from the callback deferred its teardown to here: release the
    // pipeline (without requeueing) and exit the task.
    if (stop_requested_) {
      stop_from_task();
      return true;
    }
    if (ioctl(fd_, VIDIOC_QBUF, &buffer) != 0) {
      // Without the buffer back the queue drains and the stream stalls:
      // release the pipeline so a later start() can recover.
      error = errno;
      logger_.error("VIDIOC_QBUF failed (errno {}: {}); stopping the camera", error,
                    strerror(error));
      stop_from_task();
      return true;
    }
  } else if (error == EAGAIN || error == ETIMEDOUT || error == EPERM) {
    // No frame within the timeout (esp_video reports its DQBUF timeout as
    // EPERM). Not fatal - the sensor may be slow or briefly stalled - but say
    // so once if it lasts.
    if (!stall_warned_ &&
        std::chrono::steady_clock::now() - last_frame_time_ > std::chrono::seconds(2)) {
      logger_.warn("No frame from the camera for 2 s");
      stall_warned_ = true;
    }
  } else {
    logger_.error("VIDIOC_DQBUF failed (errno {}: {}); stopping the camera", error,
                  strerror(error));
    stop_from_task();
    return true;
  }
  (void)cv;
  std::unique_lock<std::mutex> lock(m);
  if (task_notified) {
    task_notified = false;
    return true;
  }
  return false;
}

//////////////////////////////
//  Controls                //
//////////////////////////////

bool Camera::control_ioctl(Control control, unsigned long request, void *arg) const {
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (fd_ < 0) {
    return false;
  }
  int fd = fd_;
  if (is_isp_control(control)) {
#if CONFIG_ESP_VIDEO_ENABLE_ISP_VIDEO_DEVICE
    if (isp_fd_ < 0) {
      isp_fd_ = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
    }
    if (isp_fd_ < 0) {
      logger_.debug("Could not open the ISP device (errno {})", errno);
      return false;
    }
    fd = isp_fd_;
#else
    return false;
#endif
  }
  return ioctl(fd, request, arg) == 0;
}

bool Camera::set_control(Control control, int32_t value) {
  struct v4l2_ext_control ctrl = {};
  ctrl.id = control_id(control);
  ctrl.value = value;
  struct v4l2_ext_controls controls = {};
  controls.ctrl_class = V4L2_CTRL_ID2CLASS(ctrl.id);
  controls.count = 1;
  controls.controls = &ctrl;
  if (!control_ioctl(control, VIDIOC_S_EXT_CTRLS, &controls)) {
    logger_.warn("Could not set control {} to {} (errno {})", static_cast<int>(control), value,
                 errno);
    return false;
  }
  return true;
}

std::optional<int32_t> Camera::get_control(Control control) const {
  struct v4l2_ext_control ctrl = {};
  ctrl.id = control_id(control);
  struct v4l2_ext_controls controls = {};
  controls.ctrl_class = V4L2_CTRL_ID2CLASS(ctrl.id);
  controls.count = 1;
  controls.controls = &ctrl;
  if (!control_ioctl(control, VIDIOC_G_EXT_CTRLS, &controls)) {
    return std::nullopt;
  }
  const int32_t value = ctrl.value; // a packed field: copy it out
  return value;
}

std::optional<Camera::ControlRange> Camera::control_range(Control control) const {
  struct v4l2_query_ext_ctrl query = {};
  query.id = control_id(control);
  if (!control_ioctl(control, VIDIOC_QUERY_EXT_CTRL, &query)) {
    return std::nullopt;
  }
  return ControlRange{
      .minimum = static_cast<int32_t>(query.minimum),
      .maximum = static_cast<int32_t>(query.maximum),
      .step = static_cast<int32_t>(query.step),
      .default_value = static_cast<int32_t>(query.default_value),
  };
}
