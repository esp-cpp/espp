#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <sdkconfig.h>

#include <driver/gpio.h>
#include <driver/i2c_master.h>

#include "base_component.hpp"
#include "task.hpp"

namespace espp {

/**
 * @brief Camera capture: a camera sensor streaming frames to a callback.
 *
 * @details `Camera` brings up a camera sensor and its capture pipeline, starts
 * a task that receives each captured frame, and hands every frame to
 * `Config::on_frame`. It owns the whole lifecycle - sensor reset, pipeline
 * start, buffer management, stopping (also from within the frame callback),
 * recovery after a capture error - so a board support package only has to say
 * how its camera is wired.
 *
 * The capture backend depends on the chip:
 *
 * - **ESP32-P4: MIPI-CSI sensors (`CsiConfig`)** through Espressif's
 *   `esp_video` (V4L2) framework, with the frames in any pixel format the
 *   pipeline offers - processed by the ISP (RGB565, RGB888, YUV422, YUV420,
 *   greyscale) or straight from the sensor (RAW8 / RAW10 / RAW12 Bayer). The
 *   sensor driver comes from `esp_cam_sensor`: enable the sensors that may be
 *   fitted in menuconfig (`Component config -> Espressif Camera Sensors
 *   Configurations`), together with the capture device
 *   (`CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE`). `esp_video` probes the
 *   enabled sensors in turn and uses the first that answers.
 * - **ESP32 and ESP32-S3: parallel (DVP) sensors (`DvpConfig`)** - OV2640,
 *   OV3660, OV5640, GC0308, ... - through Espressif's `esp32-camera` driver,
 *   which detects the sensor itself. The sensor delivers JPEG (if it encodes
 *   it), RGB565 (big-endian: `RGB565_BE`), YUV422 or greyscale. The frame
 *   sizes are the driver's fixed list (QVGA, VGA, HD, ...).
 *
 * Only one `Camera` can run at a time: both drivers keep one global pipeline.
 * start() on a second instance fails while the first is running.
 *
 * \section camera_ex1 Camera Example
 * \snippet camera_example.cpp camera example
 */
class Camera : public BaseComponent {
public:
  /// Pixel format of the captured frames.
  enum class PixelFormat : uint8_t {
    RGB565,      ///< 16-bit RGB 5-6-5, little-endian (V4L2 RGBP)
    RGB565_BE,   ///< 16-bit RGB 5-6-5, big-endian (V4L2 RGBR)
    RGB888,      ///< 24-bit RGB 8-8-8 (V4L2 RGB3)
    YUV422_UYVY, ///< YUV 4:2:2 packed, U Y0 V Y1 (V4L2 UYVY)
    YUV422_YUYV, ///< YUV 4:2:2 packed, Y0 U Y1 V (V4L2 YUYV)
    YUV420,      ///< YUV 4:2:0, in the layout the driver produces (V4L2 YU12)
    GREY,        ///< 8-bit luma only (V4L2 GREY)
    RAW8,        ///< 8-bit Bayer straight from the sensor; Frame::fourcc says the order
    RAW10,       ///< 10-bit Bayer straight from the sensor; Frame::fourcc says the order
    RAW12,       ///< 12-bit Bayer straight from the sensor; Frame::fourcc says the order
    JPEG,        ///< JPEG compressed by the sensor (sensors / pipelines that offer it)
  };

  /// A captured frame, handed to Config::on_frame. The pixel data belongs to
  /// the capture pipeline: it is valid only for the duration of the callback.
  struct Frame {
    const uint8_t *data{nullptr}; ///< The frame's bytes
    size_t size{0};               ///< Number of valid bytes at data
    uint16_t width{0};            ///< Width in pixels
    uint16_t height{0};           ///< Height in pixels
    uint32_t stride{0};           ///< Bytes per line (of the first plane); 0 if not defined
    PixelFormat format{PixelFormat::RGB565}; ///< Pixel format
    uint32_t fourcc{0};       ///< The exact V4L2 four-character code (e.g. the Bayer order of RAW)
    uint32_t sequence{0};     ///< Number of frames delivered before this one since start()
    uint64_t timestamp_us{0}; ///< When the frame was received (esp_timer_get_time()), in us
  };

  /// Callback receiving each captured frame, on the camera task.
  using frame_callback_t = std::function<void(const Frame &frame)>;

  /// How the camera sensor's SCCB (its I2C control interface) is reached.
  struct SccbConfig {
    /// The I2C master bus the sensor is on, already initialized (e.g. a BSP's
    /// internal bus, from espp::I2c::native_bus_handle()). The camera adds its
    /// sensor as a device on it; it does not create or delete the bus.
    i2c_master_bus_handle_t bus{nullptr};
    /// SCCB clock, in Hz. Many OmniVision / SmartSens sensors are unreliable
    /// above 100 kHz while they are being probed. The esp32-camera backend
    /// (ESP32 / ESP32-S3) uses CONFIG_SCCB_CLK_FREQ instead.
    uint32_t frequency_hz{100'000};
  };

  /// A sensor on the MIPI-CSI interface (ESP32-P4).
  struct CsiConfig {
    gpio_num_t reset_pin{GPIO_NUM_NC}; ///< Sensor reset GPIO, if it is on a GPIO
    gpio_num_t pwdn_pin{GPIO_NUM_NC};  ///< Sensor power-down GPIO, if it is on a GPIO
    /// Let the capture pipeline acquire the on-chip LDO channel that powers the
    /// MIPI D-PHY (shared with a MIPI-DSI display on the same rail). Set false
    /// only when something else already powers it and the pipeline must not.
    bool init_ldo{true};
  };

  /// A sensor on the parallel (DVP) camera interface (ESP32 / ESP32-S3,
  /// esp32-camera backend).
  struct DvpConfig {
    /// D0 - D7: the eight data lines, D0 first
    std::array<gpio_num_t, 8> data_pins{GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC,
                                        GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC};
    gpio_num_t vsync_pin{GPIO_NUM_NC}; ///< Vertical sync (VSYNC)
    gpio_num_t href_pin{GPIO_NUM_NC};  ///< Horizontal reference (HREF)
    gpio_num_t pclk_pin{GPIO_NUM_NC};  ///< Pixel clock from the sensor (PCLK)
    /// Clock to the sensor (XCLK), generated with LEDC; GPIO_NUM_NC when the
    /// sensor module has its own oscillator.
    gpio_num_t xclk_pin{GPIO_NUM_NC};
    uint32_t xclk_frequency_hz{20'000'000}; ///< XCLK frequency (10 or 20 MHz typically)
    uint8_t xclk_ledc_timer{0};             ///< LEDC timer generating XCLK
    uint8_t xclk_ledc_channel{0};           ///< LEDC channel generating XCLK
    gpio_num_t reset_pin{GPIO_NUM_NC};      ///< Sensor reset GPIO, if it is on a GPIO
    gpio_num_t pwdn_pin{GPIO_NUM_NC};       ///< Sensor power-down GPIO, if it is on a GPIO
    /// JPEG quality, 0 - 63 (lower is better and larger): JPEG only
    uint8_t jpeg_quality{12};
    /// The sensor's mounting: mirror (hmirror) and / or flip (vflip) its image,
    /// applied at every start before the first frame (e.g. vflip for a sensor
    /// mounted upside down). The HFLIP / VFLIP controls change them while
    /// running.
    bool hmirror{false};
    bool vflip{false}; ///< See hmirror
  };

  /// The interface the sensor is connected through. Each chip supports one of
  /// them: CsiConfig on the ESP32-P4, DvpConfig on the ESP32 / ESP32-S3.
  using Interface = std::variant<CsiConfig, DvpConfig>;

  /// Image controls. Each is applied by whichever part of the pipeline
  /// implements it (the ISP or the sensor); one that neither implements is
  /// reported as unsupported.
  enum class Control : uint8_t {
    BRIGHTNESS, ///< Brightness (ISP)
    CONTRAST,   ///< Contrast (ISP)
    SATURATION, ///< Color saturation (ISP)
    HUE,        ///< Hue (ISP)
    HFLIP,      ///< Mirror horizontally, 0 / 1 (sensor)
    VFLIP,      ///< Flip vertically, 0 / 1 (sensor)
    EXPOSURE,   ///< Absolute exposure, in sensor units (sensor)
    GAIN,       ///< Gain, in sensor units (sensor)
  };

  /// Range of a control, from control_range().
  struct ControlRange {
    int32_t minimum{0};       ///< Smallest value
    int32_t maximum{0};       ///< Largest value
    int32_t step{1};          ///< Granularity
    int32_t default_value{0}; ///< The pipeline's default
  };

  /// Camera configuration.
  struct Config {
    SccbConfig sccb{}; ///< Where the sensor's control interface is
    /// How the sensor is connected (the default is this chip's interface)
    Interface interface {
#if CONFIG_IDF_TARGET_ESP32P4
      CsiConfig {}
#else
      DvpConfig {}
#endif
    };
    /// Drive the sensor's reset line when it is not on a GPIO (e.g. on an IO
    /// expander): called with true to assert reset, then false to release it,
    /// before the pipeline starts. Return false if the line could not be set;
    /// start() then fails. Leave empty when the reset is on a GPIO (set it in
    /// the interface config) or not connected.
    std::function<bool(bool assert_reset)> reset{nullptr};
    /// Requested pixel format (the default is one every pipeline of this chip
    /// delivers: RGB565 on the ESP32-P4, big-endian RGB565 from esp32-camera)
#if CONFIG_IDF_TARGET_ESP32P4
    PixelFormat format{PixelFormat::RGB565};
#else
    PixelFormat format{PixelFormat::RGB565_BE};
#endif
    /// Requested frame width and height. 0 (either) picks the largest frame
    /// size the sensor offers in `format` that is at most `max_width` wide.
    /// The pipeline may adjust the request; width() / height() report what it
    /// chose.
    uint16_t width{0};
    /// Requested frame height (see width)
    uint16_t height{0};
    /// Widest frame size to pick when width/height are 0: 1280 on the
    /// ESP32-P4, 320 (QVGA) on the ESP32 / ESP32-S3. On the ESP32 keep the
    /// uncompressed formats at QVGA or below: its capture DMA cannot keep up
    /// with larger ones (JPEG is fine at any size the sensor offers).
#if CONFIG_IDF_TARGET_ESP32P4
    uint16_t max_width{1280};
#else
    uint16_t max_width{320};
#endif
    /// Number of capture buffers (each one whole frame, allocated by the
    /// pipeline). 2 lets the sensor fill one while the callback reads the other.
    uint8_t buffer_count{2};
    frame_callback_t on_frame{nullptr}; ///< Receives every frame (required)
    /// The camera task. It runs the frame callback and, after a stop from the
    /// callback or a capture error, the pipeline teardown: leave stack room for
    /// both.
    Task::BaseConfig task_config{
        .name = "camera", .stack_size_bytes = 6144, .priority = 5, .core_id = 0};
    Logger::Verbosity log_level{Logger::Verbosity::WARN}; ///< Log verbosity
  };

  /// Create a camera. Nothing is started until start().
  /// \param config The camera configuration
  explicit Camera(const Config &config);

  /// Stop the camera (see stop()) and release the pipeline.
  /// \note Do not destroy a Camera from its own frame callback.
  ~Camera();

  Camera(const Camera &) = delete;
  Camera &operator=(const Camera &) = delete;
  Camera(Camera &&) = delete;
  Camera &operator=(Camera &&) = delete;

  /// Start the pipeline and the camera task with the current configuration.
  /// \return true if the camera is streaming (also when it already was)
  /// \note After a stop() from the frame callback or a capture error, the
  ///       camera task tears the pipeline down itself; start() from another
  ///       task waits for that and then starts afresh. start() from the frame
  ///       callback after stop() fails: the teardown only runs once the
  ///       callback has returned.
  bool start();

  /// Replace the configuration and start the camera with it.
  /// \param config The new configuration
  /// \return true if the camera is streaming with \p config; false if it
  ///         could not start, or if it was already running (stop() first to
  ///         change the configuration)
  bool start(const Config &config);

  /// Stop streaming and release the pipeline. Safe to call from any task,
  /// including from the frame callback: there the teardown is deferred until
  /// the callback returns (the camera task cannot join itself), and the next
  /// start() or stop() from another task completes it.
  void stop();

  /// Whether the camera is streaming (false once a stop is pending).
  /// \return true while frames are being delivered
  bool is_running() const;

  /// Width of the captured frames, in pixels (0 when not running).
  /// \return The frame width
  uint16_t width() const;

  /// Height of the captured frames, in pixels (0 when not running).
  /// \return The frame height
  uint16_t height() const;

  /// Pixel format of the captured frames (the requested one while running).
  /// \return The pixel format
  PixelFormat format() const;

  /// Name of the capture device, e.g. "MIPI-CSI", or "DVP" on the ESP32 /
  /// ESP32-S3 (empty when not running).
  /// \return The device name reported by the driver
  std::string device_name() const;

  /// The sensor's native output mode while running, as its driver names it,
  /// e.g. "MIPI_2lane_24Minput_RAW10_1280x720_30fps"; on the ESP32 / ESP32-S3
  /// the sensor and frame size, e.g. "OV3660 640x480" (empty when not running
  /// or not reported).
  /// \return The sensor mode name
  std::string sensor_mode() const;

  /// Number of frames delivered to the callback since start().
  /// \return The frame count
  uint32_t frame_count() const;

  /// Pixel formats the running pipeline can deliver (empty when not running).
  /// esp32-camera (ESP32 / ESP32-S3) cannot enumerate them: there this is the
  /// formats it can request from the detected sensor (JPEG only if the sensor
  /// encodes it).
  /// \return The supported pixel formats
  std::vector<PixelFormat> supported_formats() const;

  /// Set an image control.
  /// \param control The control
  /// \param value The value (see control_range())
  /// \return true if the pipeline accepted the value; false if the camera is
  ///         not running or nothing in the pipeline implements \p control
  bool set_control(Control control, int32_t value);

  /// Read an image control.
  /// \param control The control
  /// \return The current value, or nullopt if it is not available
  std::optional<int32_t> get_control(Control control) const;

  /// Range of an image control.
  /// \param control The control
  /// \return The range, or nullopt if \p control is not available
  std::optional<ControlRange> control_range(Control control) const;

  /// Name of a pixel format, e.g. "RGB565".
  /// \param format The pixel format
  /// \return The name
  static std::string_view to_string(PixelFormat format);

  /// Bits per pixel of a pixel format (of the stored samples), 0 for JPEG.
  /// \param format The pixel format
  /// \return The bits per pixel
  static uint8_t bits_per_pixel(PixelFormat format);

protected:
  bool start_impl(const Config *new_config);
  bool start_locked();
  bool open_pipeline();
  bool choose_fourcc(uint32_t &fourcc);
  bool choose_frame_size(uint32_t fourcc, uint32_t &width, uint32_t &height);
  bool task_callback(std::mutex &m, std::condition_variable &cv, bool &task_notified);
  // backend (camera_v4l2.cpp / camera_esp32_camera.cpp): wait for and deliver
  // one frame, true when the task must exit; release the driver (with
  // io_mutex_ held)
  bool capture_frame();
  void close_backend();
  bool is_camera_task() const;
  void stop_from_task();
  void teardown_pipeline();
  bool settle_pending_stop();
  bool control_ioctl(Control control, unsigned long request, void *arg) const;

  static constexpr uint8_t MAX_BUFFERS = 8;
  // longest the camera task waits for a frame before checking for a stop
  static constexpr long DQBUF_TIMEOUT_MS = 100;

  Config config_;
  // serializes start() / stop() from different tasks (never taken on the
  // camera task, which a stop() / start() holding it may be joining)
  std::mutex lifecycle_mutex_;
  // the camera task's id, recorded by the task itself, so that stop() and
  // start() can tell they are running in the frame callback without touching
  // task_ (which another task may be replacing)
  std::atomic<Task::task_id_t> task_id_{};
  std::vector<uint32_t> device_fourccs_; // formats the capture device offers
  // serializes the control calls against the teardown (which closes the file
  // descriptors) and guards the pipeline description (device name, formats).
  // The camera task's dequeue / requeue does not take it: only that task (or a
  // task that has joined it) tears the pipeline down, and esp_video serializes
  // its buffer queue against the control ioctls itself.
  mutable std::mutex io_mutex_;
  std::unique_ptr<Task> task_;
  std::atomic<bool> initialized_{false};
  // Set while the camera task is stopping on its own: after stop() from the
  // frame callback, or a fatal capture error. A start() / stop() from another
  // task waits for that task to exit and clears it.
  std::atomic<bool> stop_requested_{false};
  bool driver_initialized_{false}; // the capture driver is initialized (needs deinit)
  int fd_{-1};                     // capture device
  mutable int isp_fd_{-1};         // ISP device, opened on the first ISP control
  std::atomic<uint16_t> width_{0};
  std::atomic<uint16_t> height_{0};
  std::atomic<uint32_t> frame_count_{0};
  uint32_t stride_{0};
  uint32_t image_size_{0};
  uint32_t fourcc_{0};
  std::string device_name_;
  std::string sensor_mode_;
  void *buffers_[MAX_BUFFERS]{};
  size_t buffer_sizes_[MAX_BUFFERS]{};
  uint8_t buffer_count_{0};
  uint32_t oversize_frames_{0};
  // camera task only: when the last frame arrived, and whether a stall has
  // been reported since
  std::chrono::steady_clock::time_point last_frame_time_{};
  bool stall_warned_{false};
};

} // namespace espp
