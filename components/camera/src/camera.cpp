#include "camera.hpp"

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

using namespace espp;

namespace {

// The capture drivers (esp_video, esp32-camera) each keep one global
// pipeline, so only one Camera may run at a time.
std::atomic<Camera *> g_active_camera{nullptr};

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

void Camera::teardown_pipeline() {
  std::lock_guard<std::mutex> lock(io_mutex_);
  close_backend();
  width_ = 0;
  height_ = 0;
  device_name_.clear();
  sensor_mode_.clear();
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
  // Wait for (and deliver) at most one frame; true when the task must exit
  // (a stop from the callback, or a capture error: both tore the pipeline
  // down already).
  if (capture_frame()) {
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
