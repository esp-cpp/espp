#include <driver/ppa.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include "m5stack-tab5.hpp"

using namespace espp;

// ISP / esp_video log tags silenced while the camera streams (see
// silence_camera_logs()). Kept in one place so they can be restored.
static constexpr const char *kCameraSilencedLogTags[] = {"ISP_CCM", "ISP", "isp_video",
                                                         "esp_video"};

////////////////////////
//  Camera Functions  //
////////////////////////

bool M5StackTab5::camera_reset(bool assert_reset) {
  // CAM_RST is on IO expander 0x43 pin P6 and is active-low: drive the output
  // LOW to hold the sensor in reset, HIGH to release it. set_io_expander_output
  // takes the desired output level, so invert the "assert" request.
  return set_io_expander_output(0x43, IO43_BIT_CAM_RST, !assert_reset);
}

espp::Camera::Config M5StackTab5::camera_config(const espp::Camera::frame_callback_t &on_frame) {
  return {
      // The SC202CS's SCCB shares the internal I2C bus (GPIO32/31) with the
      // touch controller, IMU, RTC and power monitor: the camera adds its
      // sensor to that bus instead of creating a second master on the same
      // pins. 400 kHz rather than 100 kHz: the ISP's auto-exposure writes the
      // sensor over SCCB every frame, and at 100 kHz each write holds the shared
      // bus ~4x longer, starving the (deliberately short, fail-fast) touch reads
      // and making touch feel laggy. 400 kHz is a safe SCCB speed for this
      // sensor. (The I2C master reprograms the clock per transaction, so the
      // other devices keep their own speed.)
      .sccb = {.bus = internal_i2c_.native_bus_handle(), .frequency_hz = 400'000},
      // Reset is on the IO expander (see reset below); power-down is not
      // connected.
      .interface = espp::Camera::CsiConfig{},
      // Pulse the (active-low) reset on IO expander 0x43 P6 for a clean sensor
      // power-up before the pipeline probes it. A failed expander write (e.g.
      // initialize_io_expanders() has not run) fails the start rather than
      // probing a sensor that may be held in reset.
      .reset = [this](bool assert_reset) { return camera_reset(assert_reset); },
      .format = espp::Camera::PixelFormat::RGB565,
      .on_frame = on_frame,
      .task_config = {.name = "tab5_camera",
                      .stack_size_bytes = 6 * 1024,
                      .priority = 5,
                      .core_id = 0},
  };
}

bool M5StackTab5::initialize_camera(const espp::Camera::Config &config) {
  logger_.info("Initializing camera (MIPI-CSI, SC202CS)");
  bool started = false;
  if (!camera_) {
    camera_ = std::make_unique<espp::Camera>(config);
    started = camera_->start();
  } else if (camera_->is_running()) {
    // Idempotent, matching the other initialize_* methods: keep the running
    // camera (its callback and configuration) and report success. Call
    // stop_camera() first to change them.
    logger_.warn("Camera already initialized");
    return true;
  } else {
    // stopped (or stopping): start afresh with this configuration
    started = camera_->start(config);
  }
  if (started) {
    silence_camera_logs();
  }
  return started;
}

bool M5StackTab5::initialize_camera(const camera_frame_callback_t &callback,
                                    const espp::Task::BaseConfig &task_config) {
  if (!callback) {
    logger_.error("A callback is required to receive camera frames");
    return false;
  }
  // Each frame goes through the PPA (downscale, rotate to the display, mirror /
  // flip) on the camera task before it reaches the callback.
  camera_ppa_failed_ = false; // retry a PPA registration that failed before
  auto config = camera_config([this, callback](const espp::Camera::Frame &frame) {
    process_camera_preview(frame, callback);
  });
  config.task_config = task_config;
  return initialize_camera(config);
}

void M5StackTab5::stop_camera() {
  if (!camera_) {
    return;
  }
  // From another task this waits for the camera task to exit; from the frame
  // callback it only marks the stop (the camera tears down right after the
  // callback returns).
  camera_->stop();
  restore_camera_logs();
  // From the preview callback, the frame it is reading is the preview buffer,
  // which must stay valid until the callback returns: keep the PPA client and
  // the buffer then. The next start reuses them, and the next stop_camera()
  // from another task frees them.
  if (!camera_in_preview_callback_) {
    release_camera_preview();
  }
}

uint16_t M5StackTab5::camera_width() const { return camera_ ? camera_->width() : 0; }

uint16_t M5StackTab5::camera_height() const { return camera_ ? camera_->height() : 0; }

void M5StackTab5::silence_camera_logs() {
  // Silence the ISP CCM-rejection spam. The stock SC202CS IPA config's auto
  // color-correction (esp_ipa ACC) periodically computes a CCM coefficient
  // beyond the ESP32-P4 ISP's +/-4.0 hardware limit under some illuminants. The
  // ISP driver safely rejects it and keeps the previous CCM - the image is
  // unaffected - but esp_video's ISP pipeline logs the rejection several times
  // per frame (ISP_CCM / ISP / isp_video / esp_video, all at ERROR level). That
  // per-frame *blocking* UART logging both floods the console and starves the
  // capture pipeline enough to drop frames. The out-of-range CCM is produced
  // inside the precompiled esp_ipa and cannot be fully bounded from the JSON
  // config, so silence just these tags once the camera has started (so its
  // bring-up diagnostics are still printed). A genuine CSI/ISP failure still
  // surfaces as a missing feed. The prior levels are kept so stop_camera() can
  // restore them - muting must not outlive the camera.
  std::lock_guard<std::mutex> lock(camera_logs_mutex_);
  if (camera_logs_silenced_) {
    return;
  }
  for (size_t i = 0; i < std::size(kCameraSilencedLogTags); ++i) {
    camera_prev_log_levels_[i] = esp_log_level_get(kCameraSilencedLogTags[i]);
    esp_log_level_set(kCameraSilencedLogTags[i], ESP_LOG_NONE);
  }
  camera_logs_silenced_ = true;
}

void M5StackTab5::restore_camera_logs() {
  std::lock_guard<std::mutex> lock(camera_logs_mutex_);
  if (!camera_logs_silenced_) {
    return;
  }
  for (size_t i = 0; i < std::size(kCameraSilencedLogTags); ++i) {
    esp_log_level_set(kCameraSilencedLogTags[i],
                      static_cast<esp_log_level_t>(camera_prev_log_levels_[i]));
  }
  camera_logs_silenced_ = false;
}

void M5StackTab5::release_camera_preview() {
  // Only called while the camera task is not running a preview (see
  // stop_camera()), so nothing else touches these.
  if (camera_ppa_client_) {
    ppa_unregister_client(camera_ppa_client_);
    camera_ppa_client_ = nullptr;
  }
  if (camera_preview_buffer_) {
    heap_caps_free(camera_preview_buffer_);
    camera_preview_buffer_ = nullptr;
    camera_preview_bytes_ = 0;
  }
  camera_preview_width_ = 0;
  camera_preview_height_ = 0;
}

bool M5StackTab5::ensure_camera_preview_buffer(uint16_t frame_width, uint16_t frame_height) {
  const int factor = (camera_requested_scale_ == CameraScale::FULL)      ? 1
                     : (camera_requested_scale_ == CameraScale::QUARTER) ? 4
                                                                         : 2;
  const uint16_t w = static_cast<uint16_t>((frame_width / factor) & ~1u);
  const uint16_t h = static_cast<uint16_t>((frame_height / factor) & ~1u);
  if (camera_preview_buffer_ && w == camera_preview_width_ && h == camera_preview_height_) {
    return true;
  }
  static constexpr size_t kCacheAlign = 128; // PPA output buffer alignment (L2 line)
  const size_t data_bytes = static_cast<size_t>(w) * h * 2;
  const size_t needed = (data_bytes + kCacheAlign - 1) / kCacheAlign * kCacheAlign;
  // Allocate the new buffer before freeing the old one, so the preview keeps
  // working (at the old size: the PPA scales to whatever the buffer holds) if
  // memory is short. The allocation is retried on the next frames, with the
  // warning rate-limited so a sustained OOM does not spam.
  auto *new_buf = static_cast<uint8_t *>(
      heap_caps_aligned_alloc(kCacheAlign, needed, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (new_buf == nullptr) {
    if (!camera_scale_alloc_warned_) {
      logger_.warn("Could not allocate the {}x{} camera preview buffer ({} bytes); will retry", w,
                   h, needed);
      camera_scale_alloc_warned_ = true;
    }
    return camera_preview_buffer_ != nullptr;
  }
  if (camera_preview_buffer_) {
    heap_caps_free(camera_preview_buffer_);
  }
  camera_preview_buffer_ = new_buf;
  camera_preview_bytes_ = needed;
  camera_preview_width_ = w;
  camera_preview_height_ = h;
  camera_scale_alloc_warned_ = false;
  logger_.info("Camera preview: {}x{} RGB565 (PPA)", w, h);
  return true;
}

void M5StackTab5::apply_camera_controls() {
  std::lock_guard<std::mutex> lock(camera_controls_mutex_);
  if (!camera_controls_dirty_) {
    return;
  }
  camera_controls_dirty_ = false;
  // Mirror / flip are applied by the PPA pass (the sensor rejects V4L2 HFLIP /
  // VFLIP on the capture device), and the scale by the size of the preview
  // buffer, which ensure_camera_preview_buffer() then adjusts.
  camera_active_hmirror_ = camera_controls_.hmirror;
  camera_active_vflip_ = camera_controls_.vflip;
  camera_requested_scale_ = camera_controls_.scale;
}

void M5StackTab5::set_camera_controls(const CameraControls &controls) {
  std::lock_guard<std::mutex> lock(camera_controls_mutex_);
  camera_controls_ = controls;
  camera_controls_dirty_ = true;
}

M5StackTab5::CameraControls M5StackTab5::camera_controls() const {
  std::lock_guard<std::mutex> lock(camera_controls_mutex_);
  return camera_controls_;
}

void M5StackTab5::process_camera_preview(const espp::Camera::Frame &frame,
                                         const camera_frame_callback_t &callback) {
  // Runs on the camera task, so the PPA client, the preview buffer and the
  // active controls are only used from this one thread (and released by
  // stop_camera() once the task has stopped).
  if (frame.format != espp::Camera::PixelFormat::RGB565) {
    return; // camera_config() asks for RGB565; the PPA pass below assumes it
  }
  if (!camera_ppa_client_) {
    if (camera_ppa_failed_) {
      return;
    }
    // One PPA pass per frame scales, rotates and mirrors it. Throttle the PPA's
    // AXI bursts (default 128 bytes): full-length PPA bursts against PSRAM are
    // known to starve the DSI panel's continuous framebuffer scan-out DMA and
    // underrun its FIFO, streaking the display (see the display PPA client in
    // video.cpp and lvgl/lvgl#9590). The camera PPA runs every frame
    // concurrently with display flushes, so keep its bursts short too.
    ppa_client_config_t ppa_cfg = {};
    ppa_cfg.oper_type = PPA_OPERATION_SRM;
    ppa_cfg.data_burst_length = PPA_DATA_BURST_LENGTH_64;
    if (ppa_register_client(&ppa_cfg, &camera_ppa_client_) != ESP_OK) {
      logger_.error("Could not register the camera PPA client; no camera preview");
      camera_ppa_client_ = nullptr;
      camera_ppa_failed_ = true;
      return;
    }
  }
  apply_camera_controls();
  if (!ensure_camera_preview_buffer(frame.width, frame.height)) {
    return;
  }

  // Rotate the frame to match the current display orientation. The camera is
  // fixed to the tablet, so as the display is rotated the captured scene tilts;
  // rotating here keeps the scene upright in the (rotated) UI. Two parts: (1)
  // follow the display rotation using the same LVGL->step mapping as the
  // display flush (LVGL 90/180/270 -> 1/2/3 quarter-turns), and (2) add a fixed
  // mount offset, because the sensor is mounted turned 90 deg clockwise
  // relative to the panel. If the feed is still turned, adjust
  // kCameraMountSteps (0..3, each step = 90 deg CCW). For a net 90/270 turn the
  // output width/height are swapped.
  static constexpr int kCameraMountSteps = 3; // +270 CCW == 90 deg clockwise
  // Read the display rotation from the atomic cached by the display flush; the
  // LVGL rotation enum values are 0/1/2/3 quarter-turns. Do not call LVGL from
  // this (non-GUI) thread.
  int disp_steps = camera_display_rotation_.load(std::memory_order_relaxed) & 3;
  int steps = (disp_steps + kCameraMountSteps) & 3;
  ppa_srm_rotation_angle_t angle = PPA_SRM_ROTATION_ANGLE_0;
  uint16_t out_w = camera_preview_width_;
  uint16_t out_h = camera_preview_height_;
  if (steps == 1) {
    angle = PPA_SRM_ROTATION_ANGLE_90;
    out_w = camera_preview_height_;
    out_h = camera_preview_width_;
  } else if (steps == 2) {
    angle = PPA_SRM_ROTATION_ANGLE_180;
  } else if (steps == 3) {
    angle = PPA_SRM_ROTATION_ANGLE_270;
    out_w = camera_preview_height_;
    out_h = camera_preview_width_;
  }
  // Downscale + rotate + mirror the frame into the preview buffer in one pass.
  ppa_srm_oper_config_t srm = {};
  srm.in.buffer = frame.data;
  srm.in.pic_w = frame.width;
  srm.in.pic_h = frame.height;
  srm.in.block_w = frame.width;
  srm.in.block_h = frame.height;
  srm.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  srm.out.buffer = camera_preview_buffer_;
  srm.out.buffer_size = camera_preview_bytes_;
  srm.out.pic_w = out_w;
  srm.out.pic_h = out_h;
  srm.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  srm.rotation_angle = angle;
  // scale is applied in the input axes (before rotation), so it is the same
  // regardless of the rotation angle.
  srm.scale_x = static_cast<float>(camera_preview_width_) / static_cast<float>(frame.width);
  srm.scale_y = static_cast<float>(camera_preview_height_) / static_cast<float>(frame.height);
  // If a flip comes out on the wrong axis in a rotated orientation, swap these.
  srm.mirror_x = camera_active_hmirror_;
  srm.mirror_y = camera_active_vflip_;
  srm.mode = PPA_TRANS_MODE_BLOCKING;
  if (ppa_do_scale_rotate_mirror(camera_ppa_client_, &srm) != ESP_OK) {
    return;
  }
  // stop_camera() from the callback must not free the preview buffer it is
  // reading (see stop_camera())
  camera_in_preview_callback_ = true;
  callback(camera_preview_buffer_, out_w, out_h, static_cast<size_t>(out_w) * out_h * 2);
  camera_in_preview_callback_ = false;
}
