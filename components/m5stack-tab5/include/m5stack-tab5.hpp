#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <driver/gpio.h>
#include <driver/i2s_std.h>
#include <driver/i2s_tdm.h>
#include <driver/ppa.h>
#include <driver/sdmmc_host.h>
#include <driver/spi_master.h>
#include <driver/uart.h>
#include <hal/spi_types.h>

#include <esp_lcd_mipi_dsi.h>
#include <esp_lcd_panel_interface.h>
#include <esp_lcd_panel_io.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>

#include "audio.hpp"
#include "base_component.hpp"
#include "battery_lion.hpp"
#include "camera.hpp"
// #include "ble_gatt_server.hpp"
#include "bmi270.hpp"
#include "display.hpp"
#include "es7210_codec.hpp"
#include "es8388_codec.hpp"
#include "gt911.hpp"
#include "i2c.hpp"
#include "ili9881.hpp"
#include "ina226.hpp"
#include "interrupt.hpp"
#include "led.hpp"
#include "pi4ioe5v.hpp"
#include "rx8130ce.hpp"
#include "sdcard.hpp"
#include "st7121.hpp"
#include "st7123.hpp"
#include "st7123touch.hpp"
#include "touchpad_input.hpp"
// #include "wifi_ap.hpp"
// #include "wifi_sta.hpp"

namespace espp {
/// The M5StackTab5 class provides an interface to the M5Stack Tab5 development board.
///
/// The class provides access to the following features:
/// - 5" 720p MIPI-DSI Display with multi-touch (auto-detects the fitted
///   revision: ILI9881C + GT911 touch, ST7123 TDDI, or ST7121 TDDI)
/// - Dual audio codecs (ES8388 + ES7210 AEC)
/// - BMI270 6-axis IMU sensor
/// - MIPI-CSI camera (SC202CS) via espp::Camera (esp_video / V4L2)
/// - ESP32-C6 wireless module (Wi-Fi 6, Thread, ZigBee)
/// - USB-A Host and USB-C OTG ports
/// - RS-485 industrial interface (not yet implemented)
/// - Grove and M5-Bus expansion headers (not yet implemented)
/// - microSD card slot
/// - NP-F550 removable battery with battery management via INA226
/// - Real-time clock (RX8130CE)
/// - Multiple buttons and interrupts
///
/// The class is a singleton and can be accessed using the get() method.
///
/// \section m5stack_tab5_example Example
/// \snippet m5stack_tab5_example.cpp m5stack tab5 example
class M5StackTab5 : public BaseComponent {
public:
  /// Alias for the button callback function
  using button_callback_t = espp::Interrupt::event_callback_fn;

  /// Alias for the I/O Expanders (IOX) used by the Tab5
  using IoExpander = espp::Pi4ioe5v;

  /// Alias for the pixel type used by the Tab5 display
  using Pixel = lv_color16_t;

  /// Alias for the low-level display driver interface
  using DisplayDriver = espp::display_drivers::Controller;

  /// Enum for display controller type. The Tab5 has shipped with three display
  /// revisions: ILI9881C + separate GT911 touch (original, pre Oct-2025),
  /// ST7123 TDDI (integrated touch), and ST7121 TDDI (newest). The two ST
  /// parts need different init sequences / DSI timing and are told apart by
  /// their touch firmware version (1 = ST7121, 3 = ST7123).
  enum class DisplayController { UNKNOWN, ILI9881, ST7123, ST7121 };

  DisplayController detect_display_controller();

  /// Get the detected display controller type
  /// \return The display controller type
  DisplayController get_display_controller() const { return display_controller_; }

  /// Get a string name for the display controller
  /// \return String name of the controller
  const char *get_display_controller_name() const {
    return get_display_controller_name(display_controller_);
  }

  /// Get a string name for the display controller
  /// \return String name of the controller
  const char *get_display_controller_name(DisplayController controller) const {
    switch (controller) {
    case DisplayController::ILI9881:
      return "ILI9881";
    case DisplayController::ST7123:
      return "ST7123";
    case DisplayController::ST7121:
      return "ST7121";
    default:
      return "Unknown";
    }
  }

  /// Whether the controller is one of the Sitronix TDDI parts (ST7123/ST7121),
  /// which integrate the touch engine (same protocol, I2C 0x55) with the
  /// display driver.
  static constexpr bool is_st_tddi(DisplayController controller) {
    return controller == DisplayController::ST7123 || controller == DisplayController::ST7121;
  }

  /// Alias for the GT911 touch controller used by the Tab5 (ILI9881 variant)
  using TouchDriver = espp::Gt911;

  /// Alias for the Sitronix integrated touch controller (ST7123 and ST7121
  /// variants — both TDDI parts speak the same touch protocol at I2C 0x55)
  using St7123TouchDriver = espp::St7123Touch;

  /// Alias for the multi-touch state (every finger) of the Tab5 touchpad
  using TouchState = espp::TouchState;
  /// Alias for the touchpad data used by the Tab5 touchpad
  using TouchpadData = espp::TouchpadData;

  /// Alias for the RTC used by the Tab5
  using Rtc = espp::Rx8130ce<>;

  /// Alias the IMU used by the Tab5
  using Imu = espp::Bmi270<espp::bmi270::Interface::I2C>;

  /// Alias the INA226 battery power monitor
  using BatteryMonitor = espp::Ina226;

  /// Alias for the touch callback when touch events are received
  using touch_callback_t = std::function<void(const TouchpadData &)>;

  /// Alias for the camera frame callback. Called from the camera task with each
  /// captured frame: \p data is the pixel buffer (RGB565, \p width x \p height),
  /// valid only for the duration of the callback, and \p length is its size in
  /// bytes. Copy the data if it needs to outlive the call.
  using camera_frame_callback_t =
      std::function<void(const uint8_t *data, int width, int height, size_t length)>;

  /// Mount point for the uSD card on the TDeck.
  static constexpr char mount_point[] = "/sdcard";

  /// Battery status structure
  struct BatteryStatus {
    float voltage_v;      ///< Battery voltage in volts
    float current_ma;     ///< Battery current in milliamps
    float power_mw;       ///< Battery power in milliwatts
    float charge_percent; ///< Estimated charge percentage (0-100): espp::BatteryLion's
                          ///< estimate, from the rest voltage and the charge counted
                          ///< while charging (the voltage under charge reads high)
    bool is_charging;     ///< True if battery is charging
    bool is_present;      ///< True if a battery is in the bay (pack voltage reads at least
                          ///< 5.5 V; an empty bay reads the charger's ~1.9 V open-circuit
                          ///< output). With charging enabled, the IP2326 retrying to charge
                          ///< an empty bay pulses its output up to 8.4 V, so with the charger
                          ///< on a reading that high counts only if a reading with the charger
                          ///< off saw the pack, after 20 s of readings with no empty-bay one,
                          ///< or while charge current flows. With charging enabled, read the
                          ///< status at least every 3 s: a longer gap could hide an empty-bay
                          ///< reading, so it starts the 20 s over. Leave charging disabled
                          ///< when false: those retries also put a periodic pop on the speaker.
  };

  /// Expansion port configuration
  enum class ExpansionPort {
    GROVE,   ///< Grove connector
    M5_BUS,  ///< M5-Bus connector
    STAMP,   ///< STAMP expansion pads
    GPIO_EXT ///< GPIO extension header
  };

  /// @brief Access the singleton instance of the M5StackTab5 class
  /// @return Reference to the singleton instance of the M5StackTab5 class
  static M5StackTab5 &get() {
    static M5StackTab5 instance;
    return instance;
  }

  M5StackTab5(const M5StackTab5 &) = delete;
  M5StackTab5 &operator=(const M5StackTab5 &) = delete;
  M5StackTab5(M5StackTab5 &&) = delete;
  M5StackTab5 &operator=(M5StackTab5 &&) = delete;

  /// Get a reference to the internal I2C bus
  /// \return A reference to the internal I2C bus
  /// \note The internal I2C bus is used for touchscreen, audio codecs, IMU, RTC, and power
  /// monitoring
  I2c &internal_i2c() { return internal_i2c_; }

  /// Get a reference to the interrupts
  /// \return A reference to the interrupts
  espp::Interrupt &interrupts() { return interrupts_; }

  /////////////////////////////////////////////////////////////////////////////
  // Display & Touchpad
  /////////////////////////////////////////////////////////////////////////////

  /// How initialize_lcd() sets the panel up
  struct LcdConfig {
    /// Let the DPI panel copy esp_lcd_panel_draw_bitmap() areas into its
    /// frame buffer with the DMA2D engine instead of the CPU (on ESP-IDF 6.0
    /// and later only on the ST7123 / ST7121 panels: the ILI9881 panel keeps
    /// CPU copies). That takes the copies' PSRAM traffic off the CPU, which
    /// otherwise can starve the panel's scan-out DMA, but DMA2D costs about
    /// 3 KB of internal DMA-capable RAM. Only unrotated LVGL flushes,
    /// write_lcd_lines() and the software rotation fallback use
    /// draw_bitmap(): rotated flushes go through the PPA straight into the
    /// frame buffer, so an application that always rotates (e.g. landscape)
    /// can turn this off and lose nothing.
    bool dma2d_enabled{true};
  };

  /// Initialize the LCD (low level display driver, MIPI-DSI + ST7703)
  /// \return true if the LCD was successfully initialized, false otherwise
  bool initialize_lcd();

  /// Initialize the LCD (low level display driver, MIPI-DSI + ST7703)
  /// \param config How to set the panel up
  /// \return true if the LCD was successfully initialized, false otherwise
  bool initialize_lcd(const LcdConfig &config);

  /// How initialize_display() sets LVGL up
  struct DisplayConfig {
    /// Size of each of LVGL's two draw buffers, in pixels. They are allocated
    /// in PSRAM, as is the rotation scratch buffer of the same size. Ignored
    /// with render_to_frame_buffers_enabled.
    size_t pixel_buffer_size{1280 * 720 / 10};
    /// Let LVGL render in DIRECT mode straight into the DPI panel's frame
    /// buffers (see frame_buffers()) instead of into separate draw buffers.
    /// No draw buffers and no rotation scratch buffer are allocated, and a
    /// finished frame is shown by switching the panel to its frame buffer
    /// instead of copying it. Needs initialize_lcd() first and
    /// CONFIG_M5STACK_TAB5_DPI_NUM_FBS >= 2.
    /// The BSP's flush shows each frame with present_frame(), so LVGL never
    /// draws into the buffer the panel is still scanning out (no tearing).
    /// \note The display rotation must stay at 0: LVGL cannot rotate in DIRECT
    ///       mode. Pixels written with write_lcd_lines() are lost at the next
    ///       frame switch.
    /// \note If you install your own LVGL flush callback, call
    ///       lv_display_flush_ready() once for every call of it (LVGL waits
    ///       for it before flushing the next area), or register a wait
    ///       callback with lv_display_set_flush_wait_cb(); the transfer-done
    ///       interrupt no longer does it.
    bool render_to_frame_buffers_enabled{false};
  };

  /// Initialize the LVGL display
  /// \param pixel_buffer_size The size of the pixel buffer
  /// \return true if the display was successfully initialized, false otherwise
  bool initialize_display(size_t pixel_buffer_size = 1280 * 720 / 10);

  /// Initialize the LVGL display
  /// \param config How to set LVGL up (draw buffers, or the panel's frame buffers)
  /// \return true if the display was successfully initialized, false otherwise
  bool initialize_display(const DisplayConfig &config);

  /// Initialize the GT911 multi-touch controller
  /// \param callback The touchpad callback
  /// \return true if the touchpad was successfully initialized, false otherwise
  bool initialize_touch(const touch_callback_t &callback = nullptr);

  /// Get the number of bytes per pixel for the display
  /// \return The number of bytes per pixel
  size_t bytes_per_pixel() const { return sizeof(Pixel); }

  /// Get the touchpad input
  /// \return A shared pointer to the touchpad input
  std::shared_ptr<TouchpadInput> touchpad_input() const { return touchpad_input_; }

  /// Get the most recent touchpad data
  /// \return The touchpad data
  TouchpadData touchpad_data() const {
    std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
    return touchpad_data_;
  }

  /// Get the most recent multi-touch state: every finger the controller
  /// reported, in raw (native) coordinates, as of the same update that
  /// produced touchpad_data(). The touch callback may call this to see all
  /// the fingers behind the primary point it was handed.
  /// \return The touch state
  TouchState touch_state() const {
    std::lock_guard<std::recursive_mutex> lock(touchpad_data_mutex_);
    return touch_state_;
  }

  /// Convert a multi-touch state from raw readings to display coordinates
  /// (every point, the way touchpad_convert() converts the primary one)
  /// \param state The touch state to convert
  /// \return The converted touch state
  TouchState touch_state_convert(const TouchState &state) const;

  /// Get the touchpad data for LVGL integration
  /// \param num_touch_points The number of touch points
  /// \param x The x coordinate
  /// \param y The y coordinate
  /// \param btn_state The button state (0 = button released, 1 = button pressed)
  void touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y, uint8_t *btn_state);

  /// Convert touchpad data from raw reading to display coordinates
  /// \param data The touchpad data to convert
  /// \return The converted touchpad data
  /// \note Uses the touch_invert_x and touch_invert_y settings to determine
  ///       if the x and y coordinates should be inverted
  TouchpadData touchpad_convert(const TouchpadData &data) const;

  /// Set the display brightness
  /// \param brightness The brightness as a percentage (0-100)
  void brightness(float brightness);

  /// Get the display brightness
  /// \return The brightness as a percentage (0-100)
  float brightness() const;

  /// Enable/disable the LCD backlight (routes through IO expander if mapped)
  void set_backlight_enabled(bool enable);

  /// Query backlight enable state if readable
  /// \return true if enabled, false if disabled; std::nullopt if unknown
  std::optional<bool> is_backlight_enabled() const;

  /// Get the display width in pixels
  /// \return The display width in pixels
  static constexpr size_t display_width() { return display_width_; }

  /// Get the display height in pixels
  /// \return The display height in pixels
  static constexpr size_t display_height() { return display_height_; }

  /// Get the display width in pixels, according to the current orientation
  /// \return The display width in pixels, according to the current orientation
  size_t rotated_display_width() const;

  /// Get the display height in pixels, according to the current orientation
  /// \return The display height in pixels, according to the current orientation
  size_t rotated_display_height() const;

  /// Get a shared pointer to the low-level display driver
  /// \return A shared pointer to the display driver
  const std::shared_ptr<DisplayDriver> &display_driver() const { return display_driver_; }

  /// Most frame buffers the DPI panel driver supports (ESP-IDF's limit)
  static constexpr size_t max_frame_buffers = 3;

  /// Get the DPI panel's frame buffers
  /// \return The CONFIG_M5STACK_TAB5_DPI_NUM_FBS frame buffers initialize_lcd()
  ///         got from the panel driver, each frame_buffer_size() bytes
  ///         (display_width() x display_height() RGB565 pixels) in PSRAM and
  ///         cache-line aligned; empty until initialize_lcd() succeeded
  /// \note The panel scans one of them out all the time. Passing a pointer
  ///       inside one of them to esp_lcd_panel_draw_bitmap() makes the panel
  ///       switch to that buffer (after a cache write-back) instead of copying
  ///       it. This lets an application render (e.g. LVGL in DIRECT mode)
  ///       straight into the frame buffers; see also
  ///       DisplayConfig::render_to_frame_buffers_enabled.
  /// \note If you install your own LVGL flush callback, call
  ///       lv_display_flush_ready() once for every call of it (LVGL waits
  ///       for it before flushing the next area), or register a wait
  ///       callback with lv_display_set_flush_wait_cb(); the transfer-done
  ///       interrupt no longer does it.
  std::span<void *const> frame_buffers() const {
    // frame_buffers_ is written before initialize_lcd() opens the gate
    if (!lcd_initialized_.load(std::memory_order_acquire)) {
      return {};
    }
    return {frame_buffers_.data(), num_frame_buffers_};
  }

  /// Get the size of one DPI frame buffer
  /// \return The size of one frame buffer in bytes
  static constexpr size_t frame_buffer_size() {
    return display_width_ * display_height_ * sizeof(Pixel);
  }

  /// Show a whole frame that is already in one of the panel's frame buffers,
  /// and wait until the panel scans it out
  ///
  /// The tear-free way to switch frame buffers, e.g. at the end of an LVGL
  /// DIRECT-mode frame. esp_lcd_panel_draw_bitmap() on a frame buffer only
  /// writes the cache back and records the buffer as the next one to scan
  /// out; the panel's DMA switches to it when it starts its next frame.
  /// Until then it is still reading the previous buffer, so drawing into that
  /// one at once would tear. This waits for the DMA's frame-done event (the
  /// moment it restarts on the new buffer), after which the previous buffer
  /// is free. (on_color_trans_done cannot be used for this: for a frame
  /// buffer the driver calls it synchronously, before the switch.)
  ///
  /// \param frame_buffer A pointer inside one of frame_buffers() (its start, or any
  ///        address in it: the buffer that contains it is shown)
  /// \param timeout_ms How long to wait for the switch
  /// \return true once the panel scans the frame out, or at once if the wait
  ///         is disabled or unavailable (see set_vsync_enabled()); false if
  ///         the panel has only one frame buffer (CONFIG_M5STACK_TAB5_DPI_NUM_FBS
  ///         must be >= 2: with one there is nothing to switch, and no frame
  ///         that is safe to draw into afterwards), \p frame_buffer is not
  ///         inside one of frame_buffers(), a previous transfer is wedged, or
  ///         the wait timed out (the switch is still queued; carry on rather
  ///         than stall). Callers are serialized: one presenter at a time.
  /// \note Waits at most one panel refresh period (about 17 ms; 21 ms on the
  ///       ILI9881 panel) when the panel is running - two on ESP-IDF before
  ///       v5.5.5 / v6.0.3, whose frame-done event is the DSI bridge's VSYNC
  ///       rather than the DMA's re-arm (see present_frame() in video.cpp).
  ///       Do not call it from an ISR.
  bool present_frame(const void *frame_buffer, uint32_t timeout_ms = 100);

  /// Enable or disable the wait in present_frame()
  /// \param enabled false: present_frame() queues the switch and returns at
  ///        once (faster, but the next frame can tear). present_frame()
  ///        disables the wait itself after a few consecutive timeouts (a
  ///        frame-done event that never arrives); pass true to arm it again.
  ///        Re-arming starts a new outage episode: the consecutive-timeout
  ///        count and the once-per-episode timeout warning are reset, so a
  ///        later stall is logged again.
  void set_vsync_enabled(bool enabled) {
    vsync_timeouts_in_a_row_ = 0;
    if (enabled) {
      vsync_timeout_logged_.store(false, std::memory_order_relaxed);
    }
    vsync_enabled_.store(enabled, std::memory_order_relaxed);
  }

  /// Whether present_frame() waits for the frame-buffer switch
  /// \return true if the wait is enabled (the default)
  bool vsync_enabled() const { return vsync_enabled_.load(std::memory_order_relaxed); }

  /// Write lines to the LCD
  /// \param xs The x start coordinate
  /// \param ys The y start coordinate
  /// \param xe The x end coordinate
  /// \param ye The y end coordinate
  /// \param data The data to write
  /// \param user_data User data to pass to the lower-level transport
  /// \note Synchronous: serialized with the LVGL flush and returns once the
  ///       panel driver has finished copying `data` (or after a bounded wait
  ///       if the completion never arrives), so the caller may reuse `data`
  ///       immediately afterwards.
  void write_lcd_lines(int xs, int ys, int xe, int ye, const uint8_t *data, uint32_t user_data);
  // Issue one draw_bitmap for a direct write and block until the DPI copy
  // completes. Caller must hold panel_op_mutex_ and have waited for the
  // transfer in flight (wait_for_transfer_idle()). Returns false if the draw
  // was rejected/failed (no completion will arrive) or if the completion did
  // not arrive within the bounded wait (the copy may still be reading `data`).
  bool draw_and_wait(int x1, int y1, int x2, int y2, const void *data);
  // Make sure the software-rotation scratch buffer exists (allocated lazily,
  // see CONFIG_M5STACK_TAB5_ROTATION_SOFTWARE_FALLBACK). Returns false if the
  // fallback is disabled or the allocation failed.
  bool ensure_rotation_scratch_buffer();
  // Size the scratch buffer needs (set by initialize_display() from the LVGL
  // draw buffer size, cache-line aligned); 0 until then.
  size_t rotation_scratch_bytes_{0};

  /////////////////////////////////////////////////////////////////////////////
  // Audio System
  /////////////////////////////////////////////////////////////////////////////

  /// How initialize_audio() sets the audio system up: the application's side of
  /// espp::Audio (the board's wiring is filled in by initialize_audio()). Start
  /// from default_audio_config() to keep this board's defaults.
  /// - sample_rate: The audio sample rate, in Hz
  /// - playback_enabled: Set up playback: the I2S TX channel, the ES8388 DAC,
  ///   the speaker and the playback task. Without it play_audio() queues
  ///   nothing.
  /// - recording_enabled: Set up recording: the I2S RX channel, the ES7210
  ///   microphones and the microphone task. Without it start_audio_recording()
  ///   fails.
  /// - playback_buffer_size / playback_buffer_caps: the stream play_audio()
  ///   queues into (0: about 67 ms of audio; larger lets one play_audio() call
  ///   queue a whole UI sound, e.g. in MALLOC_CAP_SPIRAM)
  /// - playback_task_config / recording_task_config: the audio tasks (the
  ///   recording callback runs on the recording task)
  /// \note Each I2S channel has a DMA ring of about 11.5 KB of internal DMA-
  ///       capable RAM, and each task's stack is in internal RAM too, so an
  ///       application that only plays (or only records) saves that memory by
  ///       turning the other direction off.
  using AudioConfig = espp::Audio::AppConfig;

  /// The board's default AudioConfig: 48 kHz, playback and recording, and the
  /// tasks "tab5_audio out" / "tab5_audio in" with this board's stack, priority
  /// and core.
  /// \return The default AudioConfig
  static AudioConfig default_audio_config();

  /// Initialize the audio system with the default AudioConfig: ES8388
  /// playback and ES7210 recording at 48 kHz
  /// \return true if the audio system was successfully initialized, false otherwise
  bool initialize_audio();

  /// Initialize the audio system (ES8388 codec + ES7210 AEC)
  /// \param config The sample rate, which directions to set up, and the task
  ///        configuration
  /// \return true if the audio system was successfully initialized, false
  ///         otherwise (also when neither playback nor recording is enabled)
  /// \note A failure part way through undoes what was set up before it (the
  ///       I2S channels and their DMA rings, the stream buffer, the tasks, the
  ///       codecs), so the call can be retried.
  bool initialize_audio(const AudioConfig &config);

  /// Initialize the audio system (ES8388 codec + ES7210 AEC) for playback and
  /// recording
  /// \param sample_rate The audio sample rate
  /// \param task_config The task configuration for the audio task
  /// \return true if the audio system was successfully initialized, false otherwise
  [[deprecated("use initialize_audio(const AudioConfig &) instead")]] bool
  initialize_audio(uint32_t sample_rate,
                   const espp::Task::BaseConfig &task_config = {
                       .name = "tab5_audio",
                       .stack_size_bytes = CONFIG_M5STACK_TAB5_AUDIO_TASK_STACK_SIZE,
                       .priority = 20,
                       .core_id = 1});

  /// Stop the audio system and free what initialize_audio() set up (the
  /// speaker is switched off). Idempotent.
  /// \note The audio methods below may be called from any task meanwhile,
  ///       but initialize_audio() and deinitialize_audio() must not run
  ///       concurrently with each other, nor from an audio callback.
  void deinitialize_audio();

  /// Whether the audio system is initialized
  /// \return True if initialize_audio() succeeded (until deinitialize_audio())
  bool is_audio_initialized() const {
    auto audio = audio_.load();
    return audio && audio->is_initialized();
  }

  /// The audio component, for anything the BSP methods below do not expose
  /// \return The audio component, or nullptr before initialize_audio()
  /// \note deinitialize_audio() releases the hardware even while the returned
  ///       pointer is held: the object is then uninitialized (its methods
  ///       fail / return 0), and a later initialize_audio() makes a new one.
  std::shared_ptr<espp::Audio> audio() const { return audio_.load(); }

  /// Enable or disable the speaker amplifier
  /// \param enable True to enable, false to disable
  /// \note initialize_audio() enables it when playback is set up.
  void enable_audio(bool enable);

  /// Set the audio volume
  /// \param volume The volume as a percentage (0-100)
  /// \note Before initialize_audio() (or without playback) the value is
  ///       stored and applied when playback starts.
  void volume(float volume);

  /// Get the audio volume
  /// \return The volume as a percentage (0-100)
  float volume() const;

  /// Mute or unmute the audio
  /// \param mute True to mute, false to unmute
  /// \note Before initialize_audio() (or without playback) the value is
  ///       stored and applied when playback starts.
  void mute(bool mute);

  /// Check if audio is muted
  /// \return True if muted, false otherwise
  bool is_muted() const;

  /// Get the audio sample rate
  /// \return The audio sample rate, in Hz
  uint32_t audio_sample_rate() const;

  /// Set the audio sample rate (the I2S clocks and the codecs). The audio
  /// queued for playback is dropped, since it was for the old rate.
  /// \param sample_rate The audio sample rate, in Hz
  /// \return True on success (false before initialize_audio())
  bool audio_sample_rate(uint32_t sample_rate);

  /// Get the audio buffer size
  /// \return The size of one playback block, in bytes (1/60 s of audio)
  size_t audio_buffer_size() const;

  /// Play audio data
  /// \param data The audio data to play (16-bit signed interleaved stereo)
  /// \param num_bytes The number of bytes to play
  /// \return The number of bytes actually queued (may be less than \p
  ///         num_bytes if the internal stream buffer is full)
  /// \note This function is non-blocking and queues the data for the audio
  ///       task to play; to stream data larger than the internal buffer,
  ///       call it repeatedly, advancing by the returned number of bytes
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(const uint8_t *data, size_t num_bytes);

  /// Play audio data
  /// \param data The audio data to play (16-bit signed interleaved stereo)
  /// \return The number of bytes actually queued (may be less than the data
  ///         size if the internal stream buffer is full)
  /// \note This function is non-blocking and queues the data for the audio
  ///       task to play; to stream data larger than the internal buffer,
  ///       call it repeatedly, advancing by the returned number of bytes
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(std::span<const uint8_t> data);

  /// Drop the audio queued for playback
  void clear_audio();

  /// Start recording audio
  /// \param callback Function to call with recorded audio data: 16-bit
  ///        signed interleaved stereo (ES7210 microphone 1 on the left slot,
  ///        microphone 2 on the right) at audio_sample_rate()
  /// \return True if recording started successfully (false, among other
  ///         reasons, when initialize_audio() did not enable recording)
  /// \note The callback runs in the dedicated microphone task's context (a
  ///       separate task from audio playback), so keep it quick and non-
  ///       blocking and size that task's stack accordingly
  bool start_audio_recording(std::function<void(const uint8_t *data, size_t length)> callback);

  /// Stop recording audio. Once it returns the callback is not called again
  /// (unless it is called from the callback itself).
  void stop_audio_recording();

  /// Set the microphone volume
  /// \param volume The volume as a percentage (0 - 100), mapped onto the
  ///        ES7210 analog microphone gain range (0 dB - +37.5 dB)
  /// \note Before initialize_audio() (or without recording) the value is
  ///       stored and applied when recording starts.
  void microphone_volume(float volume);

  /// Get the microphone volume
  /// \return The microphone volume as a percentage (0 - 100)
  float microphone_volume() const;

  /////////////////////////////////////////////////////////////////////////////
  // Camera (MIPI-CSI, SC202CS)
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the on-board MIPI-CSI camera and start streaming frames.
  ///
  /// Brings up the ESP32-P4 camera pipeline (MIPI-CSI receiver + ISP + sensor)
  /// with espp::Camera (esp_video / V4L2) in RGB565, and starts a task that
  /// runs each captured frame through the PPA (downscaled, rotated to match the
  /// display and mirrored / flipped as set by set_camera_controls()) and
  /// delivers the result to \p callback. The camera sensor's SCCB shares the
  /// internal I2C bus. For the sensor's own frames (and other pixel formats),
  /// use initialize_camera(const espp::Camera::Config &) instead.
  ///
  /// \param callback Function called from the camera task with each RGB565
  ///        frame (see camera_frame_callback_t). Keep it quick and non-blocking.
  /// \param task_config The configuration for the camera task
  /// \return true if the camera is streaming, also if it already was (its
  ///         callback and configuration are then kept: stop_camera() first to
  ///         change them); false if it could not start
  /// \note The internal I2C bus must be initialized first (the sensor is on it);
  ///       initialize_io_expanders() must also have run (camera reset is on an
  ///       IO expander). The callback runs in the camera task's context.
  /// \note After a stop_camera() from the frame callback (or a fatal capture
  ///       error) the camera task tears the pipeline down itself before it
  ///       exits; calling this from another context waits for that teardown
  ///       and then initializes afresh. Because that teardown (including
  ///       esp_video_deinit()) runs on the camera task, \p task_config must
  ///       leave stack room for it as well as for the callback.
  bool initialize_camera(const camera_frame_callback_t &callback,
                         const espp::Task::BaseConfig &task_config = {.name = "tab5_camera",
                                                                      .stack_size_bytes = 6 * 1024,
                                                                      .priority = 5,
                                                                      .core_id = 0});

  /// Stop the camera stream and release the camera pipeline.
  /// \note Safe to call from any context, including from within the camera
  ///       frame callback itself. The camera task cannot join itself, so in
  ///       that case the stop is deferred: the frame's \c data stays valid
  ///       until the callback returns, no further frames are delivered, and the
  ///       task tears the pipeline down and exits right after the callback
  ///       returns. The exited task object is cleaned up by the next
  ///       stop_camera() or initialize_camera() call from another context,
  ///       which first waits for that teardown to finish. To restart the
  ///       camera, call initialize_camera() from another context; calling it
  ///       from the callback after stop_camera() fails.
  void stop_camera();

  /// Get the width of the captured camera frames, in pixels
  /// \return The camera frame width (0 if the camera is not initialized)
  uint16_t camera_width() const;

  /// Get the height of the captured camera frames, in pixels
  /// \return The camera frame height (0 if the camera is not initialized)
  uint16_t camera_height() const;

  /// Assert or release the camera reset line (IO expander 0x43 P6, active-low)
  /// \param assert_reset True to hold the camera in reset, false to release it
  /// \return true if the IO expander write succeeded, false otherwise
  bool camera_reset(bool assert_reset);

  /// Camera preview scale: the PPA downscales each frame by this factor before
  /// it is delivered, trading resolution for lower per-frame CPU / PSRAM cost.
  enum class CameraScale {
    FULL,    ///< No downscale (native, e.g. 1280x720) - sharpest, heaviest
    HALF,    ///< 1/2 (e.g. 640x360) - the default
    QUARTER, ///< 1/4 (e.g. 320x180) - lightest
  };

  /// Adjustable camera controls, applied by the camera task.
  ///
  /// Only exposes the controls that are effective on the Tab5: the preview
  /// scale and the mirror / flip (both done in the PPA). Exposure / white
  /// balance / color are driven by the ISP auto pipeline and are not manually
  /// overridable here.
  struct CameraControls {
    CameraScale scale{CameraScale::HALF};
    bool hmirror{false}; ///< Horizontal mirror
    bool vflip{false};   ///< Vertical flip
  };

  /// Update the camera controls. Thread-safe: the change is applied by the
  /// camera task on its next iteration, so this is safe to call from the GUI.
  /// \param controls The desired controls
  void set_camera_controls(const CameraControls &controls);

  /// Get the current (last requested) camera controls.
  /// \return The camera controls
  CameraControls camera_controls() const;

  /// The camera configuration for this board: the SC202CS's SCCB on the
  /// internal I2C bus at 400 kHz, its reset through the IO expander (see
  /// camera_reset()), RGB565 frames. Change what the application needs (pixel
  /// format, frame size, buffer count, task) and pass it to
  /// initialize_camera(const espp::Camera::Config &).
  /// \param on_frame Function receiving each frame (see espp::Camera::Frame)
  /// \return The camera configuration
  espp::Camera::Config camera_config(const espp::Camera::frame_callback_t &on_frame);

  /// Initialize the camera with a configuration from camera_config(), and
  /// start streaming. The frames reach \c on_frame as the sensor delivers them
  /// (e.g. 1280x720, in the configured pixel format): the PPA preview and
  /// set_camera_controls() only apply to initialize_camera(callback).
  /// \param config The camera configuration
  /// \return true if the camera is streaming, also if it already was (its
  ///         callback and configuration are then kept: stop_camera() first to
  ///         change them)
  /// \note initialize_io_expanders() must have run (the reset is on one).
  bool initialize_camera(const espp::Camera::Config &config);

  /// The camera, for its image controls (set_control(), ...) and frame
  /// information. nullptr before the first initialize_camera().
  /// \note The SC202CS rejects the sensor flip controls; use
  ///       set_camera_controls() (PPA mirror / flip) instead.
  /// \return Pointer to the camera, or nullptr
  espp::Camera *camera() { return camera_.get(); }

  /////////////////////////////////////////////////////////////////////////////
  // IMU & Sensors
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the BMI270 6-axis IMU
  /// \param orientation_filter Optional orientation filter function
  /// \return True if IMU was successfully initialized
  bool initialize_imu(const Imu::filter_fn &orientation_filter = nullptr);

  /// Get the IMU instance
  /// \return Shared pointer to the IMU
  std::shared_ptr<Imu> imu() const { return imu_; }

  /////////////////////////////////////////////////////////////////////////////
  // Power Management & Battery
  /////////////////////////////////////////////////////////////////////////////

  /// The battery pack, for the state of charge estimate (see
  /// BatteryStatus::charge_percent)
  struct BatteryConfig {
    float capacity_mah{2000.0f};         ///< The pack's capacity (the Tab5's NP-F550: 2000 mAh)
    float internal_resistance_ohm{0.1f}; ///< The pack's and its path's resistance, for the
                                         ///< I x R correction of the voltage under charge
  };

  /// Initialize battery monitoring (INA226) for the Tab5's 2000 mAh NP-F550
  /// \return True if battery monitoring was successfully initialized
  bool initialize_battery_monitoring();

  /// Initialize battery monitoring (INA226)
  /// \param config The battery pack
  /// \return True if battery monitoring was successfully initialized
  bool initialize_battery_monitoring(const BatteryConfig &config);

  /// Get the latest battery status from the INA226
  /// \return Battery status structure
  BatteryStatus read_battery_status();

  /// Get the most recent cached battery status
  /// \return Battery status structure
  /// \note This does not read from the INA226, use read_battery_status() to get
  ///       the latest data
  BatteryStatus get_battery_status() const;

  /// Enable or disable battery charging
  /// \param enable True to enable charging, false to disable
  void enable_battery_charging(bool enable);

  /// Get the Battery Monitor Instance (INA226)
  /// \return Shared pointer to the battery monitor
  std::shared_ptr<BatteryMonitor> battery_monitor() const { return battery_monitor_; };

  /////////////////////////////////////////////////////////////////////////////
  // Real-Time Clock
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the RX8130CE real-time clock
  /// \return True if RTC was successfully initialized
  bool initialize_rtc();

  /// Set the RTC time
  /// \param unix_timestamp Unix timestamp to set
  /// \return True if time was set successfully
  bool set_rtc_time(uint64_t unix_timestamp);

  /// Set the RTC time
  /// \param time The time to set
  /// \return True if time was set successfully
  bool set_rtc_time(const std::tm &time);

  /// Get the RTC time
  /// \param time The time structure to fill
  /// \return True if time was retrieved successfully
  bool get_rtc_time(std::tm &time);

  /// Get the RTC time
  /// \return Unix timestamp, or 0 if RTC not initialized
  uint64_t get_unix_time();

  /// Enable RTC wake-up interrupt
  /// \param seconds_from_now Seconds from now to wake up
  /// \return True if wake-up was set successfully
  bool set_rtc_wakeup(uint32_t seconds_from_now);

  /// Get the RTC instance
  /// \return Shared pointer to the RTC
  std::shared_ptr<Rtc> rtc() const { return rtc_; }

  /////////////////////////////////////////////////////////////////////////////
  // Buttons & GPIO
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the button
  /// \param callback The callback function to call when pressed
  /// \return True if button was successfully initialized
  bool initialize_button(const button_callback_t &callback = nullptr);

  /// Get the button state
  /// \return True if pressed, false otherwise
  bool button_state() const;

  /////////////////////////////////////////////////////////////////////////////
  // IO Expanders (PI4IOE5V6408)
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the on-board IO expanders at addresses 0x43 and 0x44
  /// Configures required directions and safe default output states.
  bool initialize_io_expanders();

  /// Control the LCD reset (active-low) routed via IO expander (0x43 P4)
  /// \param assert_reset True drives reset low; false releases reset high.
  /// \return true on success
  bool lcd_reset(bool assert_reset);

  /// Control the GT911 touch reset (active-low) via IO expander (0x43 P5)
  /// \param assert_reset True drives reset low; false releases reset high.
  /// \return true on success
  bool touch_reset(bool assert_reset);

  /// Enable/disable the speaker amplifier (NS4150B SPK_EN on 0x43 P1)
  /// \param enable True to enable speaker, false to disable
  /// \return true on success
  bool set_speaker_enabled(bool enable);

  /// Enable/disable battery charging (IP2326 CHG_EN on 0x44 P7)
  /// \param enable True to enable charging, false to disable
  /// \return true on success
  /// \note This is the requested state. While speaker playback pauses charging
  ///       (see set_charging_pause_on_playback_enabled()), a request to enable
  ///       is remembered and applied when playback has stopped.
  bool set_charging_enabled(bool enable);

  /// Whether speaker playback pauses battery charging (default: enabled).
  /// With the IP2326 charger enabled, every audio transient on the speaker
  /// comes with a pop, whatever the charge current (measured on the Tab5:
  /// clean with CHG_EN low, popping with it high even when the pack is full
  /// and the charger idles). So while audio is being played the charger is
  /// switched off, and switched back on CHARGING_RESUME_DELAY_MS after the
  /// last audio block; charging a pack between sounds is not affected.
  /// Disabling this leaves the charger alone while audio plays.
  /// \param enable True to pause charging during playback
  void set_charging_pause_on_playback_enabled(bool enable);

  /// \return Whether speaker playback pauses battery charging
  bool charging_pause_on_playback_enabled() const {
    return charging_pause_on_playback_enabled_.load(std::memory_order_relaxed);
  }

  /// Switch the 5 V supply of the USB-A host jack (USB_5V_EN on the 0x44 IO
  /// expander). On by default after initialize_io_expanders(); turn it off and
  /// back on to power-cycle an attached device (e.g. so a device attached at
  /// boot sees the same VBUS + host sequence as a hot-plug).
  /// \param enable True to power the jack.
  /// \return True on success (requires initialize_io_expanders()).
  bool set_usb_a_power(bool enable);

  /// Read battery charging status (IP2326 CHG_STAT on 0x44 P6)
  /// Returns true if charging is indicated asserted.
  bool get_charging_status();

  /// Generic helpers to control IO expander pins (0x43/0x44)
  /// These perform read-modify-write on the output latch.
  /// \param address 7-bit expander I2C address (e.g. 0x43 or 0x44)
  /// \param bit     Bit index 0..7
  /// \param level   Desired output level
  /// \return true on success
  bool set_io_expander_output(uint8_t address, uint8_t bit, bool level);

  /// Read a single output bit from the expander output register
  /// \param address 7-bit expander I2C address (e.g. 0x43 or 0x44)
  /// \param bit Bit index 0..7
  /// \return std::optional<bool> containing the output state, or std::nullopt on error
  std::optional<bool> get_io_expander_output(uint8_t address, uint8_t bit);

  /// Read a single input bit from the expander input register
  /// \param address 7-bit expander I2C address (e.g. 0x43 or 0x44)
  /// \param bit Bit index 0..7
  /// \return std::optional<bool> containing the input state, or std::nullopt on error
  std::optional<bool> get_io_expander_input(uint8_t address, uint8_t bit);

  /////////////////////////////////////////////////////////////////////////////
  // uSD Card
  /////////////////////////////////////////////////////////////////////////////

  /// Configuration for the uSD card
  struct SdCardConfig {
    bool format_if_mount_failed = false;    ///< Format the uSD card if mount failed
    int max_files = 5;                      ///< The maximum number of files to open at once
    size_t allocation_unit_size = 2 * 1024; ///< The allocation unit size in bytes
  };

  /// Initialize microSD / uSD card
  /// \param config Configuration for the uSD card
  /// \return True if uSD card was successfully initialized
  bool initialize_sdcard(const SdCardConfig &config);

  /// Check if the SD card is initialized and its volume is currently mounted
  /// \return True if the SD card is available (false after
  ///         sdcard_component()->unmount())
  bool is_sd_card_available() const;

  /// Get the uSD card
  /// \return A pointer to the uSD card
  /// \note nullptr until initialize_sdcard() succeeded. The card stays valid while
  ///       its volume is unmounted (sdcard_component()->unmount()), e.g. to hand it
  ///       to a USB host through espp::UsbDevice's MSC function.
  sdmmc_card_t *sdcard() const { return sdcard_ ? sdcard_->card() : nullptr; }

  /// Get the SD card component: mount() / unmount() (e.g. to hand the card to a
  /// USB host with the usb_device MSC function), format(), card_info(),
  /// volume_info(), ...
  /// \return The component, or nullptr until initialize_sdcard() succeeded
  espp::SdCard *sdcard_component() const { return sdcard_.get(); }

  /// Get SD card info
  /// \param size_mb Pointer to store size in MB
  /// \param free_mb Pointer to store free space in MB
  /// \return True if info retrieved successfully
  bool get_sd_card_info(uint32_t *size_mb, uint32_t *free_mb) const;

protected:
  M5StackTab5();

  bool update_touch();
  bool update_battery_status();

  // Hardware pin definitions based on Tab5 specifications

  // ESP32-P4 Main Controller pins
  static constexpr size_t display_width_ = 720;
  static constexpr size_t display_height_ = 1280;

  // Internal I2C (GT911 touch, ES8388/ES7210 audio, BMI270 IMU, RX8130CE RTC, INA226 power,
  // PI4IOE5V6408 IO expanders)
  static constexpr auto internal_i2c_port = I2C_NUM_0;
  static constexpr auto internal_i2c_clock_speed = 1000 * 1000;
  static constexpr gpio_num_t internal_i2c_sda = GPIO_NUM_31; // Int SDA
  static constexpr gpio_num_t internal_i2c_scl = GPIO_NUM_32; // Int SCL

  // IO expander bit mapping
  static constexpr uint8_t IO43_BIT_SPK_EN = 1;   // P1
  static constexpr uint8_t IO43_BIT_LCD_RST = 4;  // P4
  static constexpr uint8_t IO43_BIT_TP_RST = 5;   // P5
  static constexpr uint8_t IO43_BIT_CAM_RST = 6;  // P6
  static constexpr uint8_t IO44_BIT_CHG_EN = 7;   // P7
  static constexpr uint8_t IO44_BIT_CHG_STAT = 6; // P6

  // IOX pins (0x43 PI4IO)
  static constexpr int HP_DET_PIN = (1 << 7);  // HP_DETECT (via PI4IOE5V6408 P7)
  static constexpr int CAM_RST_PIN = (1 << 6); // CAM_RST (via PI4IOE5V6408 P6)
  static constexpr int TP_RST_PIN = (1 << 5);  // TP_RST (via PI4IOE5V6408 P5)
  static constexpr int LCD_RST_PIN = (1 << 4); // LCD_RST (via PI4IOE5V6408 P4)
  // NOTE: pin 3 is not used in Tab5 design
  static constexpr int EXT_5V_EN_PIN = (1 << 2); // EXT_5V_EN (via PI4IOE5V6408 P2)
  static constexpr int SPK_EN_PIN = (1 << 1);    // SPK_EN (via PI4IOE5V6408 P1)
  // NOTE: pin 0 is not used in Tab5 design

  static constexpr uint8_t IOX_0x43_OUTPUTS =
      CAM_RST_PIN | TP_RST_PIN | LCD_RST_PIN | EXT_5V_EN_PIN | SPK_EN_PIN;
  static constexpr uint8_t IOX_0x43_INPUTS = HP_DET_PIN;
  // 0 = input, 1 = output
  static constexpr uint8_t IOX_0x43_DIRECTION_MASK = IOX_0x43_OUTPUTS;
  static constexpr uint8_t IOX_0x43_HIGH_Z_MASK = 0x00;                 // No high-Z outputs
  static constexpr uint8_t IOX_0x43_DEFAULT_OUTPUTS = IOX_0x43_OUTPUTS; // All outputs high to start
  static constexpr uint8_t IOX_0x43_PULL_UPS =
      CAM_RST_PIN | TP_RST_PIN | LCD_RST_PIN | EXT_5V_EN_PIN | SPK_EN_PIN;
  static constexpr uint8_t IOX_0x43_PULL_DOWNS = 0;

  // IOX pins (0x44 PI4IO)
  static constexpr int CHG_EN_PIN = (1 << 7);       // CHG_EN (via PI4IOE5V6408 P7)
  static constexpr int CHG_STAT_PIN = (1 << 6);     // CHG_STAT (via PI4IOE5V6408 P6)
  static constexpr int N_CHG_QC_EN_PIN = (1 << 5);  // N_CHG_QC_EN (via PI4IOE5V6408 P5)
  static constexpr int PWROFF_PLUSE_PIN = (1 << 4); // PWROFF_PLUSE (via PI4IOE5V6408 P4)
  static constexpr int USB_5V_EN_PIN = (1 << 3);    // USB_5V_EN (via PI4IOE5V6408 P5)
  // NOTE: pin 2 is not used in Tab5 design
  // NOTE: pin 1 is not used in Tab5 design
  static constexpr int WLAN_PWR_EN_PIN = (1 << 0); // WLAN_PWR_EN (via PI4IOE5V6408 P0)

  static constexpr uint8_t IOX_0x44_OUTPUTS =
      CHG_EN_PIN | N_CHG_QC_EN_PIN | PWROFF_PLUSE_PIN | USB_5V_EN_PIN | WLAN_PWR_EN_PIN;
  static constexpr uint8_t IOX_0x44_INPUTS = CHG_STAT_PIN;
  // 0 = input, 1 = output
  static constexpr uint8_t IOX_0x44_DIRECTION_MASK = IOX_0x44_OUTPUTS;
  static constexpr uint8_t IOX_0x44_HIGH_Z_MASK = (1 << 2) | (1 << 1); // P2, P1 are high-Z
  static constexpr uint8_t IOX_0x44_DEFAULT_OUTPUTS =
      WLAN_PWR_EN_PIN | USB_5V_EN_PIN; // Default outputs
  static constexpr uint8_t IOX_0x44_PULL_UPS =
      USB_5V_EN_PIN | WLAN_PWR_EN_PIN | PWROFF_PLUSE_PIN | N_CHG_QC_EN_PIN | CHG_EN_PIN;
  static constexpr uint8_t IOX_0x44_PULL_DOWNS = CHG_STAT_PIN;

  // button
  static constexpr gpio_num_t button_io = GPIO_NUM_35; // BOOT button

  // Display & Touch
  static constexpr gpio_num_t lcd_backlight_io = GPIO_NUM_22;   // LEDA
  static constexpr gpio_num_t touch_interrupt_io = GPIO_NUM_23; // TP_INT
  static constexpr bool backlight_value = true;
  static constexpr bool invert_colors = false;
  static constexpr auto rotation = espp::DisplayRotation::LANDSCAPE;
  static constexpr bool mirror_x = false;
  static constexpr bool mirror_y = false;
  static constexpr bool swap_xy = false;
  static constexpr bool swap_color_order = false;
  // touch
  static constexpr bool touch_swap_xy = false;
  static constexpr bool touch_invert_x = false;
  static constexpr bool touch_invert_y = false;

  // Audio
  static constexpr gpio_num_t audio_cdata_io = GPIO_NUM_31;  // CDATA (shared with I2C)
  static constexpr gpio_num_t audio_cclk_io = GPIO_NUM_32;   // CCLK (shared with I2C)
  static constexpr gpio_num_t audio_mclk_io = GPIO_NUM_30;   // MCLK (shared ES8388/ES7210)
  static constexpr gpio_num_t audio_sclk_io = GPIO_NUM_27;   // SCLK (shared ES8388/ES7210)
  static constexpr gpio_num_t audio_lrck_io = GPIO_NUM_29;   // LRCK (shared ES8388/ES7210)
  static constexpr gpio_num_t audio_dsdin_io = GPIO_NUM_26;  // ES8388 DSDIN
  static constexpr gpio_num_t audio_asdout_io = GPIO_NUM_28; // ES7210 ASDOUT

  // Camera
  static constexpr gpio_num_t camera_scl_io = GPIO_NUM_32;  // CAM_SCL (shared with I2C)
  static constexpr gpio_num_t camera_sda_io = GPIO_NUM_31;  // CAM_SDA (shared with I2C)
  static constexpr gpio_num_t camera_mclk_io = GPIO_NUM_36; // CAM_MCLK
  static constexpr gpio_num_t camera_reset_io = GPIO_NUM_6; // CAM_RST (via PI4IOE5V6408 P6)

  // ESP32-C6 Communication (SDIO)
  static constexpr gpio_num_t c6_sdio_d0_io = GPIO_NUM_11;  // SDIO2_D0
  static constexpr gpio_num_t c6_sdio_d1_io = GPIO_NUM_10;  // SDIO2_D1
  static constexpr gpio_num_t c6_sdio_d2_io = GPIO_NUM_9;   // SDIO2_D2
  static constexpr gpio_num_t c6_sdio_d3_io = GPIO_NUM_8;   // SDIO2_D3
  static constexpr gpio_num_t c6_sdio_cmd_io = GPIO_NUM_13; // SDIO2_CMD
  static constexpr gpio_num_t c6_sdio_clk_io = GPIO_NUM_12; // SDIO2_CK
  static constexpr gpio_num_t c6_reset_io = GPIO_NUM_15;    // C6 RESET
  static constexpr gpio_num_t c6_io2_io = GPIO_NUM_14;      // C6 IO2

  // microSD (SPI)
  static constexpr gpio_num_t sd_miso_io = GPIO_NUM_39; // MISO/DAT0
  static constexpr gpio_num_t sd_cs_io = GPIO_NUM_42;   // CS/DAT3
  static constexpr gpio_num_t sd_sck_io = GPIO_NUM_43;  // SCK/CLK
  static constexpr gpio_num_t sd_mosi_io = GPIO_NUM_44; // MOSI/CMD

  // microSD (SDIO / SDMMC)
  static constexpr gpio_num_t sd_dat0_io = GPIO_NUM_39; // MISO/DAT0
  static constexpr gpio_num_t sd_dat1_io = GPIO_NUM_40; // MISO/DAT0
  static constexpr gpio_num_t sd_dat2_io = GPIO_NUM_41; // MISO/DAT0
  static constexpr gpio_num_t sd_dat3_io = GPIO_NUM_42; // CS/DAT3
  static constexpr gpio_num_t sd_clk_io = GPIO_NUM_43;  // SCK/CLK
  static constexpr gpio_num_t sd_cmd_io = GPIO_NUM_44;  // MOSI/CMD
  // The SD card's IO pads (GPIO39-44) are powered by the ESP32-P4's internal
  // LDO channel 4 (LDO_VO4), which the SDMMC host has to switch on.
  static constexpr int sd_ldo_channel = 4;

  // RS-485
  static constexpr gpio_num_t rs485_rx_io = GPIO_NUM_21;  // RX
  static constexpr gpio_num_t rs485_tx_io = GPIO_NUM_20;  // TX
  static constexpr gpio_num_t rs485_dir_io = GPIO_NUM_34; // DIR

  // M5-Bus expansion pins
  static constexpr gpio_num_t m5bus_mosi_io = GPIO_NUM_18; // MOSI
  static constexpr gpio_num_t m5bus_miso_io = GPIO_NUM_19; // MISO
  static constexpr gpio_num_t m5bus_sck_io = GPIO_NUM_5;   // SCK
  static constexpr gpio_num_t m5bus_rxd0_io = GPIO_NUM_38; // RXD0
  static constexpr gpio_num_t m5bus_txd0_io = GPIO_NUM_37; // TXD0
  static constexpr gpio_num_t m5bus_pc_rx_io = GPIO_NUM_7; // PC_RX
  static constexpr gpio_num_t m5bus_pc_tx_io = GPIO_NUM_6; // PC_TX

  // Grove connector
  static constexpr gpio_num_t grove_gpio1_io = GPIO_NUM_53; // Yellow
  static constexpr gpio_num_t grove_gpio2_io = GPIO_NUM_54; // White

  // Additional GPIO
  static constexpr gpio_num_t gpio_16_io = GPIO_NUM_16;
  static constexpr gpio_num_t gpio_17_io = GPIO_NUM_17;
  static constexpr gpio_num_t gpio_45_io = GPIO_NUM_45;
  static constexpr gpio_num_t gpio_52_io = GPIO_NUM_52;

  // Member variables
  I2c internal_i2c_{{.port = internal_i2c_port,
                     .sda_io_num = internal_i2c_sda,
                     .scl_io_num = internal_i2c_scl,
                     .sda_pullup_en = GPIO_PULLUP_ENABLE,
                     .scl_pullup_en = GPIO_PULLUP_ENABLE,
                     .timeout_ms = 200,
                     // Standard-mode (100 kHz) shared internal bus. At 400 kHz the
                     // bus is marginal with this many devices on it - the ST7123
                     // touch reads time out and a hung transaction corrupts a
                     // concurrent BMI270 read (correlated touch I/O errors + IMU
                     // vector jumps while dragging). Per-device speed mixing
                     // (touch @100k, rest @400k) did NOT help: any 400 kHz traffic
                     // disturbs the bus. 100 kHz everywhere is clean. The IMU's
                     // 8 KB config upload is chunked (see initialize_imu) so it
                     // still fits the 200 ms transaction timeout at this speed.
                     .clk_speed = 100'000}};

  // Interrupt configurations
  espp::Interrupt::PinConfig button_interrupt_pin_{
      .gpio_num = button_io,
      .callback =
          [this](const auto &event) {
            if (button_callback_) {
              button_callback_(event);
            }
          },
      .active_level = espp::Interrupt::ActiveLevel::LOW,
      .interrupt_type = espp::Interrupt::Type::ANY_EDGE,
      .pullup_enabled = true};

  espp::Interrupt::PinConfig touch_interrupt_pin_{.gpio_num = touch_interrupt_io,
                                                  .callback =
                                                      [this](const auto &event) {
                                                        if (update_touch()) {
                                                          if (touch_callback_) {
                                                            touch_callback_(touchpad_data());
                                                          }
                                                        }
                                                      },
                                                  .active_level = espp::Interrupt::ActiveLevel::LOW,
                                                  .interrupt_type =
                                                      espp::Interrupt::Type::FALLING_EDGE,
                                                  .pullup_enabled = true};

  espp::Interrupt interrupts_{
      {.interrupts = {},
       .task_config = {.name = "tab5 interrupts",
                       .stack_size_bytes = CONFIG_M5STACK_TAB5_INTERRUPT_STACK_SIZE,
                       .priority = CONFIG_M5STACK_TAB5_INTERRUPT_PRIORITY,
                       .core_id = CONFIG_M5STACK_TAB5_INTERRUPT_CORE_ID}}};

  // Component instances
  std::shared_ptr<I2c::Device<uint8_t>> touch_i2c_device_;
  std::shared_ptr<espp::ITouchDriver>
      touch_driver_; ///< Concept-erased touch driver (GT911 or ST7123)
  std::shared_ptr<TouchpadInput> touchpad_input_;
  mutable std::recursive_mutex touchpad_data_mutex_;
  TouchpadData touchpad_data_;
  TouchState touch_state_; ///< every finger of the update behind touchpad_data_
  touch_callback_t touch_callback_{nullptr};

  std::shared_ptr<I2c::Device<uint8_t>> imu_i2c_device_;
  std::shared_ptr<Imu> imu_;

  // Button callbacks
  button_callback_t button_callback_{nullptr};

  // Audio system (espp::Audio, created by initialize_audio())
  // atomic: the forwarders may run on any task while initialize_audio() /
  // deinitialize_audio() publish / unpublish it
  std::atomic<std::shared_ptr<espp::Audio>> audio_;
  std::shared_ptr<espp::Es8388Codec> es8388_;
  std::shared_ptr<espp::Es7210Codec> es7210_;
  std::shared_ptr<I2c::Device<uint8_t>> es8388_i2c_device_;
  std::shared_ptr<I2c::Device<uint8_t>> es7210_i2c_device_;
  // the settings, kept across initialize_audio() / deinitialize_audio() and
  // passed to espp::Audio as its initial values
  std::atomic<float> volume_{50.0f};
  // microphone volume (percent), mapped onto the ES7210 analog gain range
  std::atomic<float> mic_volume_{70.0f};
  std::atomic<bool> mute_{false};

  // Camera (MIPI-CSI via espp::Camera): camera_ (below) owns the capture
  // pipeline and its task.
  //
  // initialize_camera(callback) runs each frame through the PPA (Pixel
  // Processing Accelerator) on the camera task, in one hardware pass: downscale
  // (a full-resolution frame is expensive to re-render every frame), rotate to
  // the display orientation and mirror / flip. The callback receives this
  // preview buffer, not the raw frame.
  void process_camera_preview(const espp::Camera::Frame &frame,
                              const camera_frame_callback_t &callback);
  bool ensure_camera_preview_buffer(uint16_t frame_width, uint16_t frame_height);
  void apply_camera_controls();
  // Free the PPA client and the preview buffer; only while no preview runs
  void release_camera_preview();
  void silence_camera_logs();
  void restore_camera_logs();
  std::mutex camera_logs_mutex_;
  bool camera_logs_silenced_{false}; // ISP log tags muted (restore on stop)
  int camera_prev_log_levels_[4]{};  // their prior levels (esp_log_level_t)
  // set while the preview callback runs: stop_camera() from it keeps the
  // preview buffer the callback is reading
  std::atomic<bool> camera_in_preview_callback_{false};
  ppa_client_handle_t camera_ppa_client_{nullptr};
  bool camera_ppa_failed_{false}; // registration failed: no preview until re-init
  uint8_t *camera_preview_buffer_{nullptr};
  size_t camera_preview_bytes_{0};
  uint16_t camera_preview_width_{0};
  uint16_t camera_preview_height_{0};
  // Adjustable controls: the GUI (any thread) posts a desired state here; the
  // camera task applies it to its next frame, so the PPA settings and the
  // preview-buffer (re)allocation happen in one thread.
  mutable std::mutex camera_controls_mutex_;
  CameraControls camera_controls_{};
  bool camera_controls_dirty_{false};
  bool camera_scale_alloc_warned_{false}; // rate-limit the OOM-on-scale warning
  CameraScale camera_requested_scale_{CameraScale::HALF};
  // Mirror / flip are done in the PPA pass
  bool camera_active_hmirror_{false};
  bool camera_active_vflip_{false};
  // Current display rotation (LVGL enum value 0..3), cached by the display
  // flush (which runs on the GUI thread and already reads it) so the camera
  // task can read the rotation without calling LVGL from its own thread.
  std::atomic<uint8_t> camera_display_rotation_{0};
  // Created on the first initialize_camera(). Declared after everything its
  // frame callback uses, so it is destroyed (stopping its task) first.
  std::unique_ptr<espp::Camera> camera_;

  // Power management
  std::atomic<bool> battery_monitoring_initialized_{false};
  BatteryStatus battery_status_;
  std::mutex battery_mutex_;
  // pack presence (see update_battery_status()): when the run of readings
  // with no empty-bay one began, the last reading, and whether a reading with
  // the charger off has seen a pack since the last empty-bay reading
  std::chrono::steady_clock::time_point pack_settle_start_{};
  std::optional<std::chrono::steady_clock::time_point> last_battery_reading_{};
  bool pack_confirmed_{false};
  // the state of charge estimate (2S Li-ion), reset when the bay empties; and
  // whether the last reading was charging, and its charge current (for the end
  // of a charge)
  std::unique_ptr<Battery> battery_soc_;
  bool charging_seen_{false};
  float last_charge_current_ma_{0.0f};
  // Charger vs. speaker (see set_charging_pause_on_playback_enabled()). The
  // audio playback task reports whether each block carried audio; the charger
  // is switched off on the first audio block and back on this long after the
  // last one, so consecutive sounds do not toggle it.
  static constexpr uint32_t CHARGING_RESUME_DELAY_MS = 3000;
  /// Called by the playback task for every block; pauses / resumes charging.
  void update_charging_for_audio(bool audio_active);
  /// Resume charging now if playback paused it (teardown, feature disabled).
  void resume_charging_after_audio();
  std::mutex charging_mutex_;
  bool charging_requested_{false};        // last set_charging_enabled() request
  bool charging_paused_for_audio_{false}; // CHG_EN held low by playback
  std::chrono::steady_clock::time_point charger_changed_at_{}; // the last CHG_EN write
  std::atomic<bool> charging_pause_on_playback_enabled_{true};
  std::chrono::steady_clock::time_point audio_last_active_{}; // playback task only
  std::shared_ptr<I2c::Device<uint8_t>> battery_monitor_i2c_device_;
  std::shared_ptr<BatteryMonitor> battery_monitor_;
  // IO expanders on the internal I2C (addresses 0x43 and 0x44 per Tab5 design)
  std::shared_ptr<I2c::Device<uint8_t>> ioexp_0x43_i2c_device_;
  std::shared_ptr<I2c::Device<uint8_t>> ioexp_0x44_i2c_device_;
  std::shared_ptr<IoExpander> ioexp_0x43_;
  std::shared_ptr<IoExpander> ioexp_0x44_;

  // Communication interfaces

  // uSD Card
  std::unique_ptr<espp::SdCard> sdcard_;

  // RTC
  std::atomic<bool> rtc_initialized_{false};
  std::shared_ptr<I2c::Device<uint8_t>> rtc_i2c_device_;
  std::shared_ptr<Rtc> rtc_;

  // Display state
  std::shared_ptr<Display<Pixel>> display_;
  std::shared_ptr<DisplayDriver> display_driver_{static_cast<DisplayDriver *>(nullptr)};
  std::shared_ptr<Led> backlight_;
  std::vector<Led::ChannelConfig> backlight_channel_configs_;
  struct LcdHandles {
    esp_lcd_dsi_bus_handle_t mipi_dsi_bus{nullptr}; // dsi bus handle
    esp_lcd_panel_io_handle_t io{nullptr};          // io handle
    esp_lcd_panel_handle_t panel{nullptr};          // color handle
  } lcd_handles_{};

  // Publication gate for the LCD state that flush() / write_lcd_lines() /
  // on_display_rotation() read from other threads (lcd_handles_,
  // dpi_framebuffer_ + dpi_framebuffer_bytes_, display_driver_,
  // display_controller_). Those fields are plain (non-atomic) and are written
  // by initialize_lcd() on the init thread; if the LVGL display already exists
  // (initialize_display() called first) the LVGL thread can be flushing
  // concurrently, so the readers must not touch them until they are all
  // written. initialize_lcd() only runs while this flag is false (it refuses
  // to re-initialize once the gate has opened — clearing the flag would not
  // wait for readers that already observed true), writes every field, applies
  // the initial panel rotation, and store-releases it true as its final
  // publication step; the readers load-acquire it and bail out while it is
  // false. The release/acquire pair makes all of the writes happen-before any
  // read that observes true, and the flag never transitions true -> false.
  std::atomic<bool> lcd_initialized_{false};
  // The latest rotation LVGL asked for (on_display_rotation()), recorded even
  // while the gate is closed so initialize_lcd() can apply it when the panel
  // comes up (initialize_display() may legitimately run first).
  std::atomic<DisplayRotation> requested_rotation_{rotation};

  // Serializes every panel operation. esp_lcd_panel_draw_bitmap() is
  // asynchronous and single-flight when the DMA2D hook is enabled (a second
  // call while one is in flight returns ESP_ERR_INVALID_STATE), and flush()
  // and the public, cross-thread write_lcd_lines() both issue draws, while the
  // PPA rotation writes the framebuffer directly. Every operation takes this
  // mutex and first waits for the transfer in flight (wait_for_transfer_idle()),
  // so only one transfer is ever in flight: a direct write cannot make an LVGL
  // flush's draw fail (which would leave LVGL waiting forever), a direct
  // write's completion cannot be mistaken for an LVGL flush completion, and
  // two engines never write the panel framebuffer at once.
  std::mutex panel_op_mutex_;
  // Given from the on_color_trans_done ISR for each completed draw. A direct
  // write (write_lcd_lines()) waits on it under panel_op_mutex_, i.e. draws
  // synchronously; an LVGL flush does not wait (see transfer_in_flight_).
  SemaphoreHandle_t draw_done_sem_{nullptr};
  // The LVGL flush is asynchronous: flush() issues its draw_bitmap copy (or,
  // when rotating, its PPA rotation straight into the framebuffer) and returns
  // without waiting, so LVGL renders the next area into its other draw buffer
  // while this one is being copied or rotated. Token accounting: every
  // transfer that sets transfer_in_flight_ is completed by exactly one token
  // on draw_done_sem_, given by the completion callback (complete_transfer()),
  // and whoever consumes the token under panel_op_mutex_ clears the flag -
  // wait_for_transfer_idle() for a flush's transfer, draw_and_wait() for its
  // own. The callback never clears the flag, so flag and token cannot
  // disagree across cores, and a transfer that timed out stays in flight
  // until its token is consumed. The callback also signals LVGL
  // (lv_display_flush_ready() on lvgl_flush_disp_) when lvgl_flush_pending_
  // is set, which it is only for a flush()'s transfer, so a direct write's
  // completion never reaches LVGL.
  std::atomic<bool> transfer_in_flight_{false};
  std::atomic<bool> lvgl_flush_pending_{false};
  lv_display_t *lvgl_flush_disp_{nullptr};
  // Blocks until no transfer is in flight. Caller holds panel_op_mutex_.
  // Returns false if the in-flight transfer did not complete within the bounded
  // wait; it then STAYS in flight (its token is still owed) and the caller must
  // not issue its own operation on top of it.
  bool wait_for_transfer_idle();

  // The DPI panel's (PSRAM) framebuffer, queried from esp_lcd once the panel
  // is created. flush() uses it to rotate LVGL draw buffers directly into the
  // scanned-out framebuffer with the PPA, skipping the intermediate scratch
  // buffer + draw_bitmap copy (which doubles the PSRAM traffic and can starve
  // the DSI scan-out DMA into FIFO underruns / on-screen streaking). Null when
  // unavailable, in which case flush() falls back to the scratch-buffer path.
  // Null when the PPA direct-to-framebuffer path is unavailable. Moves with
  // present_frame() to the buffer the panel scans out (written under
  // panel_op_mutex_, read on the LVGL task by flush()).
  std::atomic<void *> dpi_framebuffer_{nullptr};
  size_t dpi_framebuffer_bytes_{0};

  // The DPI panel's frame buffers (frame_buffers()), filled by initialize_lcd()
  std::array<void *, max_frame_buffers> frame_buffers_{};
  size_t num_frame_buffers_{0};
  // initialize_display() set LVGL up in DIRECT mode on the frame buffers
  // (DisplayConfig::render_to_frame_buffers_enabled)
  bool direct_render_enabled_{false};

  // Display controller detection
  DisplayController display_controller_{DisplayController::UNKNOWN};

  // original function pointer for the panel del, init
  esp_err_t (*original_panel_del_)(esp_lcd_panel_t *panel){nullptr};
  esp_err_t (*original_panel_init_)(esp_lcd_panel_t *panel){nullptr};

  void flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map);
  // Called by espp::Display (LV_EVENT_RESOLUTION_CHANGED) whenever the LVGL
  // display rotation changes; routes the rotation to the display driver
  // (MADCTL) when the active panel can honor it in hardware.
  void on_display_rotation(const DisplayRotation &rotation);
  // Gate-free core of on_display_rotation(): routes the rotation to the
  // display driver (MADCTL) when the active panel honors it in hardware.
  // Callers must guarantee display_driver_ / display_controller_ are safe to
  // read: on_display_rotation() does so via its lcd_initialized_ acquire
  // load; initialize_lcd() calls this directly on the init thread (which
  // wrote those fields) BEFORE opening the gate, so the initial scan
  // direction is programmed before any flush() can skip the PPA rotation.
  void apply_panel_rotation(const DisplayRotation &rotation);
  // Whether the active display controller applies the given LVGL rotation in
  // panel hardware (via the display driver's set_rotation()/MADCTL), making
  // buffer rotation (PPA / software) in flush() unnecessary.
  bool panel_handles_rotation(lv_display_rotation_t rotation) const;
  static bool notify_lvgl_flush_ready(esp_lcd_panel_handle_t panel,
                                      esp_lcd_dpi_panel_event_data_t *edata, void *user_ctx);
  // PPA transaction-done callback (ISR) for the non-blocking rotation flush()
  // queues into the framebuffer; user_data is the M5StackTab5 instance.
  static bool notify_ppa_trans_done(ppa_client_handle_t client, ppa_event_data_t *edata,
                                    void *user_data);
  // Shared tail of both completion callbacks: the transfer in flight is done.
  // Usually ISR context; the DPI driver's CPU copy path calls it synchronously
  // on the issuing task, so it picks the semaphore API by xPortInIsrContext().
  void complete_transfer(BaseType_t *higher_priority_task_woken);
  // Frame-done ISR (on_frame_buf_complete, on_refresh_done before ESP-IDF
  // v5.5.5 / v6.0.3): the DMA has restarted on the frame buffer queued last.
  // Gives frame_done_sem_ for present_frame().
  static bool notify_frame_done(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata,
                                void *user_ctx);
  // Given once per panel refresh by notify_frame_done() (only with more than
  // one frame buffer); present_frame() waits on it
  SemaphoreHandle_t frame_done_sem_{nullptr};
  // Serializes present_frame() end to end (queue the switch + wait for the
  // frame-done event): the event has one token and one waiter per switch.
  std::mutex present_mutex_;
  std::atomic<bool> vsync_enabled_{true};
  // A stalled panel logs one present_frame() timeout, not one per frame
  std::atomic<bool> vsync_timeout_logged_{false};
  // Consecutive present_frame() timeouts (only present_frame() touches it,
  // under present_mutex_); at kVsyncTimeoutsBeforeDisable the wait is
  // switched off so a frame-done event that never comes cannot hold the UI
  // at one frame per timeout for good.
  static constexpr int kVsyncTimeoutsBeforeDisable = 3;
  int vsync_timeouts_in_a_row_{0};

  // DSI write helpers
  void dsi_write_command(uint8_t cmd, std::span<const uint8_t> params, uint32_t flags);
  void dsi_read_command(uint8_t cmd, std::span<uint8_t> data, uint32_t flags);
}; // class M5StackTab5
} // namespace espp
