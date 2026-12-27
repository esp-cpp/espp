#pragma once

#include <atomic>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <hal/spi_ll.h>
#include <hal/spi_types.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "audio.hpp"
#include "base_component.hpp"
#include "es7210_codec.hpp"
#include "es8311_codec.hpp"
#include "gt911.hpp"
#include "i2c.hpp"
#include "icm42607.hpp"
#include "interrupt.hpp"
#include "spi.hpp"
#include "st7789.hpp"
#include "touch.hpp"
#include "touchpad_input.hpp"
#include "tt21100.hpp"

namespace espp {
/// The EspBox class provides an interface to the ESP32-S3-BOX and
/// ESP32-S3-BOX-3 development boards.
///
/// The class provides access to the following features:
/// - Touchpad
/// - Display
/// - Audio
/// - Interrupts
/// - Buttons (boot and mute)
/// - I2C
/// - IMU (Inertial Measurement Unit), 6-axis ICM42607
///
/// The class is a singleton and can be accessed using the get() method.
///
/// \section esp_box_example Example
/// \snippet esp_box_example.cpp esp box example
class EspBox : public BaseComponent {
public:
  /// Alias for the button callback function
  using button_callback_t = espp::Interrupt::event_callback_fn;

  /// Alias for the pixel type used by the ESP-Box display
  using Pixel = lv_color16_t;

  /// Alias for the display driver used by the ESP-Box display
  using DisplayDriver = espp::St7789;

  /// Alias for the touchpad data used by the ESP-Box touchpad
  using TouchpadData = espp::TouchpadData;

  /// Alias the IMU used by the ESP-Box
  using Imu = espp::Icm42607<icm42607::Interface::I2C>;

  /// Alias for the touch callback when touch events are received
  using touch_callback_t = std::function<void(const TouchpadData &)>;

  /// Maximum number of bytes that can be transferred in a single SPI
  /// transaction to the Display. 32k on the ESP32-S3.
  static constexpr size_t SPI_MAX_TRANSFER_BYTES = SPI_LL_DMA_MAX_BIT_LEN / 8;

  /// The type of the box
  enum class BoxType {
    UNKNOWN, ///< unknown box
    BOX,     ///< ESP32-S3-BOX
    BOX3,    ///< ESP32-S3-BOX-3
  };

  /// @brief Access the singleton instance of the EspBox class
  /// @return Reference to the singleton instance of the EspBox class
  static EspBox &get() {
    static EspBox instance;
    return instance;
  }

  EspBox(const EspBox &) = delete;
  EspBox &operator=(const EspBox &) = delete;
  EspBox(EspBox &&) = delete;
  EspBox &operator=(EspBox &&) = delete;

  /// Get the type of the box
  /// \return The type of the box that was detected
  /// \see BoxType
  BoxType box_type() const { return box_type_; }

  /// Get a reference to the internal I2C bus
  /// \return A reference to the internal I2C bus
  /// \note The internal I2C bus is used for the touchscreen and audio codec
  I2c &internal_i2c() { return internal_i2c_; }

  /// Get a reference to the interrupts
  /// \return A reference to the interrupts
  espp::Interrupt &interrupts() { return interrupts_; }

  /////////////////////////////////////////////////////////////////////////////
  // Touchpad
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the touchpad
  /// \param callback The touchpad callback
  /// \return true if the touchpad was successfully initialized, false otherwise
  /// \note This will configure the touchpad interrupt pin which will
  ///       automatically call the touch callback function when the touchpad is
  ///       touched
  /// \note This can be called even if you have not initialized the display or
  ///       the LCD.
  bool initialize_touch(const touch_callback_t &callback = nullptr);

  /// Get the touchpad input
  /// \return A shared pointer to the touchpad input
  std::shared_ptr<TouchpadInput> touchpad_input() const { return touchpad_input_; }

  /// Get the most recent touchpad data
  /// \return The touchpad data
  TouchpadData touchpad_data() const { return touchpad_data_; }

  /// Get the most recent touchpad data
  /// \param num_touch_points The number of touch points
  /// \param x The x coordinate
  /// \param y The y coordinate
  /// \param btn_state The button state (0 = button released, 1 = button pressed)
  /// \note This method is a convenience method for integrating with LVGL, the
  ///       data it returns is identical to the data returned by the
  ///       touchpad_data() method
  /// \see touchpad_data()
  void touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y, uint8_t *btn_state);

  /// Convert touchpad data from raw reading to display coordinates
  /// \param data The touchpad data to convert
  /// \return The converted touchpad data
  /// \note Uses the touch_invert_x and touch_invert_y settings to determine
  ///       if the x and y coordinates should be inverted
  TouchpadData touchpad_convert(const TouchpadData &data) const;

  /////////////////////////////////////////////////////////////////////////////
  // Display
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the LCD (low level display driver)
  /// \return true if the LCD was successfully initialized, false otherwise
  bool initialize_lcd();

  /// Initialize the display (lvgl display driver)
  /// \param pixel_buffer_size The size of the pixel buffer
  /// \return true if the display was successfully initialized, false otherwise
  /// \note This will also allocate two full frame buffers in the SPIRAM
  bool initialize_display(size_t pixel_buffer_size);

  /// Get the width of the LCD in pixels
  /// \return The width of the LCD in pixels
  static constexpr size_t lcd_width() { return lcd_width_; }

  /// Get the height of the LCD in pixels
  /// \return The height of the LCD in pixels
  static constexpr size_t lcd_height() { return lcd_height_; }

  /// Get the GPIO pin for the LCD data/command signal
  /// \return The GPIO pin for the LCD data/command signal
  static constexpr auto get_lcd_dc_gpio() { return lcd_dc_io; }

  /// Get the display width in pixels
  /// \return The display width in pixels
  static constexpr size_t display_width() { return lcd_width_; }

  /// Get the display height in pixels
  /// \return The display height in pixels
  static constexpr size_t display_height() { return lcd_height_; }

  /// Get the display width in pixels, according to the current orientation
  /// \return The display width in pixels, according to the current orientation
  size_t rotated_display_width() const;

  /// Get the display height in pixels, according to the current orientation
  /// \return The display height in pixels, according to the current orientation
  size_t rotated_display_height() const;

  /// Get a shared pointer to the display
  /// \return A shared pointer to the display
  std::shared_ptr<Display<Pixel>> display() const { return display_; }

  /// Get a shared pointer to the low-level display driver
  /// \return A shared pointer to the display driver
  const std::shared_ptr<DisplayDriver> &display_driver() const { return display_driver_; }

  /// Set the brightness of the backlight
  /// \param brightness The brightness of the backlight as a percentage (0 - 100)
  /// \note This function will only work after initialize_lcd() has been called
  void brightness(float brightness);

  /// Get the brightness of the backlight
  /// \return The brightness of the backlight as a percentage (0 - 100)
  /// \note This function will only work after initialize_lcd() has been called
  float brightness() const;

  /// Get the VRAM 0 pointer (DMA memory used by LVGL)
  /// \return The VRAM 0 pointer
  /// \note This is the memory used by LVGL for rendering
  /// \note This is null unless initialize_display() has been called
  Pixel *vram0() const;

  /// Get the VRAM 1 pointer (DMA memory used by LVGL)
  /// \return The VRAM 1 pointer
  /// \note This is the memory used by LVGL for rendering
  /// \note This is null unless initialize_display() has been called
  Pixel *vram1() const;

  /// Get the frame buffer 0 pointer
  /// \return The frame buffer 0 pointer
  /// \note This memory is designed to be used by the application developer and
  ///       is provided as a convenience. It is not used by the display driver.
  /// \note This is null unless initialize_display() has been called
  uint8_t *frame_buffer0() const;

  /// Get the frame buffer 1 pointer
  /// \return The frame buffer 1 pointer
  /// \note This memory is designed to be used by the application developer and
  ///       is provided as a convenience. It is not used by the display driver.
  /// \note This is null unless initialize_display() has been called
  uint8_t *frame_buffer1() const;

  /// Write a frame to the LCD
  /// \param x The x coordinate
  /// \param y The y coordinate
  /// \param width The width of the frame, in pixels
  /// \param height The height of the frame, in pixels
  /// \param data The data to write
  /// \note This method queues the data to be written to the LCD, only blocking
  ///      if there is an ongoing SPI transaction
  void write_lcd_frame(const uint16_t x, const uint16_t y, const uint16_t width,
                       const uint16_t height, uint8_t *data);

  /// Write lines to the LCD
  /// \param xs The x start coordinate
  /// \param ys The y start coordinate
  /// \param xe The x end coordinate
  /// \param ye The y end coordinate
  /// \param data The data to write
  /// \param user_data User data to pass to the SPI transaction callback
  /// \note This method queues the panel transfer asynchronously and may return
  ///       before the write has completed.
  void write_lcd_lines(int xs, int ys, int xe, int ye, const uint8_t *data, uint32_t user_data);

  /////////////////////////////////////////////////////////////////////////////
  // Button
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the boot button (side of the box)
  /// \param callback The callback function to call when the button is pressed
  /// \return true if the button was successfully initialized, false otherwise
  bool initialize_boot_button(const button_callback_t &callback = nullptr);

  /// Get the boot button state
  /// \return The button state (true = button pressed, false = button released)
  bool boot_button_state() const;

  /// Initialize the mute button (top of the box)
  /// \param callback The callback function to call when the button is pressed
  /// \return true if the button was successfully initialized, false otherwise
  bool initialize_mute_button(const button_callback_t &callback = nullptr);

  /// Get the mute button state
  /// \return The button state (true = button pressed, false = button released)
  bool mute_button_state() const;

  /////////////////////////////////////////////////////////////////////////////
  // Audio
  /////////////////////////////////////////////////////////////////////////////

  /// Get the GPIO pin for the mute button (top of the box)
  /// \return The GPIO pin for the mute button
  static constexpr auto get_mute_pin() { return mute_pin; }

  /// How initialize_audio() sets the audio system up: the application's side of
  /// espp::Audio (the board's wiring is filled in by initialize_audio()). Start
  /// from default_audio_config() to keep this board's defaults.
  /// - sample_rate: The audio sample rate, in Hz: 8000, 11025, 16000, 22050,
  ///   24000, 32000, 44100 or 48000 (the ES8311's clock coefficients; the
  ///   ES7210 supports the same rates)
  /// - playback_enabled: Set up playback: the I2S TX channel, the ES8311 DAC,
  ///   the speaker and the playback task. Without it play_audio() queues
  ///   nothing.
  /// - recording_enabled: Set up recording: the I2S RX channel, the ES7210 ADC
  ///   (the dual microphone array) and the microphone task. Without it
  ///   start_audio_recording() fails.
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
  /// tasks "box audio out" / "box audio in" with this board's stack, priority
  /// and core.
  /// \return The default AudioConfig
  static AudioConfig default_audio_config();

  /// Initialize the audio system with the default AudioConfig: ES8311
  /// playback and ES7210 recording at 48 kHz
  /// \return true if the audio system was successfully initialized, false otherwise
  bool initialize_audio();

  /// Initialize the audio system (ES8311 codec + speaker, ES7210 microphone
  /// ADC), full duplex on one I2S bus
  /// \param config The sample rate, which directions to set up, the playback
  ///        buffer and the task configuration
  /// \return true if the audio system was successfully initialized, false
  ///         otherwise (also when neither playback nor recording is enabled,
  ///         the sample rate is not one the codecs support, or no ES7210
  ///         answers at 0x40 / 0x41 when recording is enabled)
  /// \note A failure part way through undoes what was set up before it (the
  ///       I2S channels and their DMA rings, the stream buffer, the tasks, the
  ///       codecs), so the call can be retried.
  bool initialize_audio(const AudioConfig &config);

  /// Initialize the sound subsystem (playback only)
  /// \param default_audio_rate The default audio rate
  /// \param task_config The task configuration for the audio task
  /// \return true if the sound subsystem was successfully initialized, false
  ///         otherwise
  /// \note Sets up playback only, as before; initialize_microphone() adds
  ///       recording.
  [[deprecated("use initialize_audio(const AudioConfig &) instead")]] bool
  initialize_sound(uint32_t default_audio_rate = 48000,
                   const espp::Task::BaseConfig &task_config = {
                       .name = "audio", .stack_size_bytes = 4096, .priority = 19, .core_id = 1});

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

  /// Enable or disable the speaker (its power pin)
  /// \param enable True to enable, false to disable
  /// \note initialize_audio() enables it when playback is set up.
  void enable_audio(bool enable);

  /// Enable or disable sound
  /// \note This method sets the power pin to the appropriate value
  [[deprecated("use enable_audio() instead")]] void enable_sound(bool enable);

  /// Get the audio sample rate
  /// \return The audio sample rate, in Hz
  uint32_t audio_sample_rate() const;

  /// Set the audio sample rate (the I2S clocks and both codecs). The audio
  /// queued for playback is dropped, since it was for the old rate.
  /// \param sample_rate The audio sample rate, in Hz
  /// \return True on success (false before initialize_audio(), or if a codec
  ///         does not support the rate: the previous rate is kept)
  bool audio_sample_rate(uint32_t sample_rate);

  /// Get the audio buffer size
  /// \return The size of one playback block, in bytes (1/60 s of audio)
  size_t audio_buffer_size() const;

  /// Mute or unmute the audio
  /// \param mute true to mute the audio, false to unmute the audio
  /// \note Before initialize_audio() (or without playback) the value is
  ///       stored and applied when playback starts.
  void mute(bool mute);

  /// Check if the audio is muted
  /// \return true if the audio is muted, false otherwise
  bool is_muted() const;

  /// Set the volume
  /// \param volume The volume in percent (0 - 100)
  /// \note Before initialize_audio() (or without playback) the value is
  ///       stored and applied when playback starts.
  void volume(float volume);

  /// Get the volume
  /// \return The volume in percent (0 - 100)
  float volume() const;

  /// Play audio
  /// \param data The audio data to play (16-bit signed interleaved stereo)
  /// \param num_bytes The number of bytes to play
  /// \return The number of bytes actually queued (may be less than \p
  ///         num_bytes if the internal stream buffer is full)
  /// \note This function is non-blocking and queues the data for the audio
  ///       task to play; to stream data larger than the internal buffer,
  ///       call it repeatedly, advancing by the returned number of bytes
  ///       (or make the buffer larger: AudioConfig::playback_buffer_size)
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(const uint8_t *data, size_t num_bytes);

  /// Play audio
  /// \param data The audio data to play (16-bit signed interleaved stereo)
  /// \return The number of bytes actually queued (may be less than the data
  ///         size if the internal stream buffer is full)
  /// \note This function is non-blocking and queues the data for the audio
  ///       task to play; to stream data larger than the internal buffer,
  ///       call it repeatedly, advancing by the returned number of bytes
  ///       (or make the buffer larger: AudioConfig::playback_buffer_size)
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(std::span<const uint8_t> data);

  /// Play audio
  /// \param data The audio data to play (16-bit signed interleaved stereo)
  /// \return The number of bytes actually queued
  [[deprecated("use play_audio(std::span<const uint8_t>) instead")]] size_t
  play_audio(const std::vector<uint8_t> &data);

  /// Drop any queued (not yet played) audio so a subsequent play_audio() starts
  /// immediately instead of waiting behind previously queued sound. Useful for
  /// UI sounds where a new event should restart the sound for maximum
  /// responsiveness.
  void clear_audio();

  /////////////////////////////////////////////////////////////////////////////
  // Microphone
  /////////////////////////////////////////////////////////////////////////////

  /// Start recording audio
  /// \param callback Function to call with recorded audio data: 16-bit
  ///        signed interleaved stereo (microphone 1 on the left slot,
  ///        microphone 2 on the right, through the ES7210) at
  ///        audio_sample_rate()
  /// \return True if recording started successfully (false, among other
  ///         reasons, when initialize_audio() did not enable recording)
  /// \note The callback runs in the dedicated microphone task's context (a
  ///       separate task from audio playback), so keep it quick and non-
  ///       blocking and size that task's stack accordingly
  bool start_audio_recording(std::function<void(const uint8_t *data, size_t length)> callback);

  /// Stop recording audio. Once it returns the callback is not called again
  /// (unless it is called from the callback itself).
  void stop_audio_recording();

  /// Alias for the microphone callback, called with recorded audio data
  using microphone_callback_t = std::function<void(const uint8_t *data, size_t num_bytes)>;

  /// Initialize the microphones (the dual microphone array through the
  /// ES7210 ADC) and start delivering audio data to the provided callback
  /// \param callback The callback to call with recorded audio data: 16-bit
  ///        signed interleaved stereo (microphone 1 on the left slot,
  ///        microphone 2 on the right) at audio_sample_rate()
  /// \param task_config Ignored: the microphone task uses
  ///        AudioConfig::recording_task_config
  /// \return true if the microphone was successfully initialized, false
  ///         otherwise
  /// \note The audio subsystem must be initialized first. If it was set up
  ///       without recording, it is set up again with recording enabled, so
  ///       like initialize_audio() and deinitialize_audio() it must not run
  ///       concurrently with them, nor from an audio callback.
  [[deprecated("enable AudioConfig::recording_enabled and use start_audio_recording() "
               "instead")]] bool
  initialize_microphone(const microphone_callback_t &callback,
                        const espp::Task::BaseConfig &task_config = {.name = "microphone",
                                                                     .stack_size_bytes = 4096,
                                                                     .priority = 10,
                                                                     .core_id = 1});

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
  // IMU
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the IMU
  /// \note On all boxes the values of the IMU are along the axes of the
  ///       display as it is mounted (LV_DISPLAY_ROTATION_0): x to the right, y
  ///       down, and z into it. The accelerometer measures what holds the box
  ///       up, so upright on a table it gives about (0, -1, 0) g.
  /// \param orientation_filter The orientation filter, if provided
  /// \param imu_config The IMU configuration
  /// \return true if the IMU was successfully initialized, false otherwise
  bool initialize_imu(const Imu::filter_fn &orientation_filter = nullptr,
                      const Imu::ImuConfig &imu_config = {
                          .accelerometer_range = Imu::AccelerometerRange::RANGE_2G,
                          .accelerometer_odr = Imu::AccelerometerODR::ODR_400_HZ,
                          .gyroscope_range = Imu::GyroscopeRange::RANGE_2000DPS,
                          .gyroscope_odr = Imu::GyroscopeODR::ODR_400_HZ});

  /// Get the IMU
  /// \return A shared pointer to the IMU
  std::shared_ptr<Imu> imu() const;

protected:
  EspBox();
  void detect();
  bool update_touch();
  void lcd_wait_lines();

  // box 3:
  struct box3 {
    static constexpr gpio_num_t backlight_io = GPIO_NUM_47; // was 45 on ESP32-S3-BOX
    static constexpr bool reset_value = true;               // was false on ESP32-S3-BOX
    static constexpr gpio_num_t i2s_ws_io = GPIO_NUM_45;    // was 47 on ESP32-S3-BOX
    static constexpr bool touch_invert_x = false;           // was true on ESP32-S3-BOX
    static constexpr auto touch_interrupt_level = espp::Interrupt::ActiveLevel::HIGH;
    static constexpr auto touch_interrupt_type = espp::Interrupt::Type::RISING_EDGE;
    static constexpr auto touch_interrupt_pullup_enabled = false;
  }; // struct box3

  // box:
  struct box {
    static constexpr gpio_num_t backlight_io = GPIO_NUM_45;
    static constexpr bool reset_value = false;
    static constexpr gpio_num_t i2s_ws_io = GPIO_NUM_47;
    static constexpr bool touch_invert_x = true;
    static constexpr auto touch_interrupt_level = espp::Interrupt::ActiveLevel::LOW;
    static constexpr auto touch_interrupt_type = espp::Interrupt::Type::FALLING_EDGE;
    static constexpr auto touch_interrupt_pullup_enabled = true;
  }; // struct box

  // set by the detect() method using the box3 and box namespaces
  gpio_num_t backlight_io;
  bool reset_value;
  gpio_num_t i2s_ws_io;
  bool touch_invert_x;
  espp::Interrupt::ActiveLevel touch_interrupt_level = box::touch_interrupt_level;
  espp::Interrupt::Type touch_interrupt_type;
  bool touch_interrupt_pullup_enabled;

  // common:
  // button (boot button)
  static constexpr gpio_num_t boot_button_io = GPIO_NUM_0; // active low

  // internal i2c (touchscreen, audio codec)
  static constexpr auto internal_i2c_port = I2C_NUM_0;
  static constexpr auto internal_i2c_clock_speed = 400 * 1000;
  static constexpr gpio_num_t internal_i2c_sda = GPIO_NUM_8;
  static constexpr gpio_num_t internal_i2c_scl = GPIO_NUM_18;

  // LCD
  static constexpr size_t lcd_width_ = 320;
  static constexpr size_t lcd_height_ = 240;
  static constexpr size_t lcd_bytes_per_pixel = 2;
  static constexpr size_t frame_buffer_size = (((lcd_width_)*lcd_bytes_per_pixel) * lcd_height_);
  static constexpr int lcd_clock_speed = 60 * 1000 * 1000;
  static constexpr auto lcd_spi_num = SPI2_HOST;
  static constexpr gpio_num_t lcd_cs_io = GPIO_NUM_5;
  static constexpr gpio_num_t lcd_mosi_io = GPIO_NUM_6;
  static constexpr gpio_num_t lcd_sclk_io = GPIO_NUM_7;
  static constexpr gpio_num_t lcd_reset_io = GPIO_NUM_48;
  static constexpr gpio_num_t lcd_dc_io = GPIO_NUM_4;
  static constexpr bool backlight_value = true;
  static constexpr bool invert_colors = true;
  static constexpr auto rotation = espp::DisplayRotation::LANDSCAPE;
  static constexpr bool mirror_x = true;
  static constexpr bool mirror_y = true;
  static constexpr bool swap_xy = false;
  static constexpr bool swap_color_order = true;

  // touch
  static constexpr bool touch_swap_xy = false;
  static constexpr bool touch_invert_y = false;
  static constexpr gpio_num_t touch_interrupt = GPIO_NUM_3;

  // sound
  static constexpr gpio_num_t sound_power_pin = GPIO_NUM_46;
  static constexpr auto i2s_port = I2S_NUM_0;
  static constexpr gpio_num_t i2s_mck_io = GPIO_NUM_2;
  static constexpr gpio_num_t i2s_bck_io = GPIO_NUM_17;
  static constexpr gpio_num_t i2s_do_io = GPIO_NUM_15;
  static constexpr gpio_num_t i2s_di_io = GPIO_NUM_16;
  static constexpr gpio_num_t mute_pin = GPIO_NUM_1;
  static constexpr uint8_t es8311_i2c_address = 0x18;

  BoxType box_type_{BoxType::UNKNOWN};

  // TODO: allow core id configuration
  I2c internal_i2c_{{.port = internal_i2c_port,
                     .sda_io_num = internal_i2c_sda,
                     .scl_io_num = internal_i2c_scl,
                     .sda_pullup_en = GPIO_PULLUP_ENABLE,
                     .scl_pullup_en = GPIO_PULLUP_ENABLE}};

  espp::Interrupt::PinConfig boot_button_interrupt_pin_{
      .gpio_num = boot_button_io,
      .callback =
          [this](const auto &event) {
            if (boot_button_callback_) {
              boot_button_callback_(event);
            }
          },
      .active_level = espp::Interrupt::ActiveLevel::LOW,
      .interrupt_type = espp::Interrupt::Type::ANY_EDGE,
      .pullup_enabled = true};
  espp::Interrupt::PinConfig mute_button_interrupt_pin_{
      .gpio_num = mute_pin,
      .callback =
          [this](const auto &event) {
            mute(event.active);
            if (mute_button_callback_) {
              mute_button_callback_(event);
            }
          },
      .active_level = espp::Interrupt::ActiveLevel::LOW,
      .interrupt_type = espp::Interrupt::Type::ANY_EDGE,
      .pullup_enabled = true};
  // NOTE: the active level, interrupt type, and pullup configuration is set by
  // detect(), since it depends on the box type
  espp::Interrupt::PinConfig touch_interrupt_pin_{
      .gpio_num = touch_interrupt,
      .callback =
          [this](const auto &event) {
            if (update_touch()) {
              if (touch_callback_) {
                touch_callback_(touchpad_data());
              }
            }
          },
      .active_level = touch_interrupt_level,
      .filter_type = espp::Interrupt::FilterType::PIN_GLITCH_FILTER,
  };

  // we'll only add each interrupt pin if the initialize method is called
  espp::Interrupt interrupts_{
      {.interrupts = {},
       .task_config = {.name = "esp-box interrupts",
                       .stack_size_bytes = CONFIG_ESP_BOX_INTERRUPT_STACK_SIZE,
                       .priority = CONFIG_ESP_BOX_INTERRUPT_PRIORITY,
                       .core_id = CONFIG_ESP_BOX_INTERRUPT_CORE_ID}}};

  // button
  std::atomic<bool> boot_button_initialized_{false};
  button_callback_t boot_button_callback_{nullptr};
  std::atomic<bool> mute_button_initialized_{false};
  button_callback_t mute_button_callback_{nullptr};

  // touch
  std::shared_ptr<I2c::Device<uint8_t>> touch_i2c_device_;
  std::shared_ptr<ITouchDevice> touch_driver_;
  std::shared_ptr<TouchpadInput> touchpad_input_;
  std::recursive_mutex touchpad_data_mutex_;
  TouchpadData touchpad_data_;
  touch_callback_t touch_callback_{nullptr};

  // display
  std::vector<Led::ChannelConfig> backlight_channel_configs_;
  std::shared_ptr<Led> backlight_;
  std::shared_ptr<Display<Pixel>> display_;
  std::shared_ptr<DisplayDriver> display_driver_{static_cast<DisplayDriver *>(nullptr)};
  std::unique_ptr<Spi> lcd_spi_;
  std::unique_ptr<SpiPanelIo> lcd_;
  uint8_t *frame_buffer0_{nullptr};
  uint8_t *frame_buffer1_{nullptr};

  // Audio (espp::Audio, created by initialize_audio()). atomic: the
  // forwarders may run on any task while initialize_audio() /
  // deinitialize_audio() publish / unpublish it
  std::atomic<std::shared_ptr<espp::Audio>> audio_;
  std::shared_ptr<espp::Es8311Codec> es8311_;
  std::shared_ptr<I2c::Device<uint8_t>> es8311_i2c_device_;
  std::shared_ptr<espp::Es7210Codec> es7210_;
  std::shared_ptr<I2c::Device<uint8_t>> es7210_i2c_device_;
  // the last initialize_audio() configuration (for initialize_microphone())
  AudioConfig audio_config_{};
  // the settings, kept across initialize_audio() / deinitialize_audio() and
  // passed to espp::Audio as its initial values
  std::atomic<float> volume_{50.0f};
  std::atomic<bool> mute_{false};
  // microphone volume (percent), mapped onto the ES7210 analog gain range
  std::atomic<float> mic_volume_{70.0f};

  // IMU
  std::shared_ptr<I2c::Device<uint8_t>> imu_i2c_device_;
  std::shared_ptr<Imu> imu_;
}; // class EspBox
} // namespace espp

// for easy printing of BoxType using libfmt
template <> struct fmt::formatter<espp::EspBox::BoxType> : fmt::formatter<std::string> {
  template <typename FormatContext> auto format(espp::EspBox::BoxType c, FormatContext &ctx) const {
    std::string name;
    switch (c) {
    case espp::EspBox::BoxType::UNKNOWN:
      name = "UNKNOWN";
      break;
    case espp::EspBox::BoxType::BOX:
      name = "BOX";
      break;
    case espp::EspBox::BoxType::BOX3:
      name = "BOX3";
      break;
    }
    return formatter<std::string>::format(name, ctx);
  }
};
