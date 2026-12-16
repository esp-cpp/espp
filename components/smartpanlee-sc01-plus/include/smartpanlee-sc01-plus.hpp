#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <vector>

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>
#include <esp_lcd_io_i80.h>
#include <esp_lcd_panel_io.h>
#include <freertos/FreeRTOS.h>
#include <hal/spi_types.h>
#include <sdkconfig.h>
#include <sdmmc_cmd.h>

#include "audio.hpp"
#include "base_component.hpp"
#include "display.hpp"
#include "ft5x06.hpp"
#include "i2c.hpp"
#include "interrupt.hpp"
#include "lcd_transfer_gate.hpp"
#include "led.hpp"
#include "sdcard.hpp"
#include "st7796.hpp"
#include "task.hpp"
#include "touchpad_input.hpp"

namespace espp {
/// The SmartPanleeSc01Plus class provides an interface to the Smart Panlee SC01
/// Plus development board.
///
/// The class provides access to the following features:
/// - ST7796 3.5-inch 320x480 display over an 8-bit Intel 8080 style bus
/// - FT5x06 capacitive touch controller
/// - PWM backlight control
/// - I2S audio playback for the onboard speaker path (espp::Audio)
/// - SPI microSD card mounting helpers
/// - Published I2S, RS-485, and expansion pin maps
///
/// The class is a singleton and can be accessed using the get() method.
///
/// \section smartpanlee_sc01_plus_example Example
/// \snippet smartpanlee_sc01_plus_example.cpp smartpanlee sc01 plus example
class SmartPanleeSc01Plus : public BaseComponent {
public:
  /// Alias for the pixel type used by the display.
  using Pixel = lv_color16_t;
  /// Alias for the ST7796 display driver wrapper.
  using DisplayDriver = espp::St7796;
  /// Alias for the FT5x06-family capacitive touch controller.
  using TouchDriver = espp::Ft5x06;
  /// Alias for the touch data structure exposed to callers.
  using TouchpadData = espp::TouchpadData;
  /// Callback type invoked when fresh touch data is available.
  using touch_callback_t = std::function<void(const TouchpadData &)>;

  /// Published I2S pins for the SC01 Plus speaker interface.
  struct I2sPins {
    gpio_num_t mclk; ///< Optional master clock pin.
    gpio_num_t bclk; ///< I2S bit clock pin.
    gpio_num_t ws;   ///< I2S word-select / LRCLK pin.
    gpio_num_t dout; ///< I2S data-out pin.
    gpio_num_t din;  ///< Optional I2S data-in pin.
  };

  /// SPI microSD pin mapping published for the board.
  struct SdCardPins {
    gpio_num_t clk;  ///< SPI clock pin.
    gpio_num_t mosi; ///< SPI MOSI pin.
    gpio_num_t miso; ///< SPI MISO pin.
    gpio_num_t cs;   ///< SPI chip-select pin.
  };

  /// RS-485 UART control and data pins published for the board.
  struct Rs485Pins {
    gpio_num_t rts; ///< RS-485 direction-control pin.
    gpio_num_t rxd; ///< UART RX pin.
    gpio_num_t txd; ///< UART TX pin.
  };

  /// External expansion GPIOs published for the board.
  struct ExternalPins {
    gpio_num_t io1; ///< External GPIO 1.
    gpio_num_t io2; ///< External GPIO 2.
    gpio_num_t io3; ///< External GPIO 3.
    gpio_num_t io4; ///< External GPIO 4.
    gpio_num_t io5; ///< External GPIO 5.
    gpio_num_t io6; ///< External GPIO 6.
  };

  /// Configuration for mounting the optional microSD card.
  struct SdCardConfig {
    bool format_if_mount_failed{false};     ///< Format the card if mounting fails.
    int max_files{5};                       ///< Maximum number of simultaneously open files.
    size_t allocation_unit_size{16 * 1024}; ///< FAT allocation unit size in bytes.
  };

  /// Mount point used when the optional microSD card is mounted.
  static constexpr char mount_point[] = "/sdcard";

  /// Access the singleton instance.
  /// \return Reference to the singleton board-support instance.
  static SmartPanleeSc01Plus &get() {
    static SmartPanleeSc01Plus instance;
    return instance;
  }

  /// Deleted copy constructor.
  SmartPanleeSc01Plus(const SmartPanleeSc01Plus &) = delete;
  /// Deleted copy assignment operator.
  SmartPanleeSc01Plus &operator=(const SmartPanleeSc01Plus &) = delete;
  /// Deleted move constructor.
  SmartPanleeSc01Plus(SmartPanleeSc01Plus &&) = delete;
  /// Deleted move assignment operator.
  SmartPanleeSc01Plus &operator=(SmartPanleeSc01Plus &&) = delete;

  /// Get the published I2S pin mapping for the board.
  /// \return I2S pin mapping.
  static constexpr I2sPins i2s_pins() {
    return {GPIO_NUM_NC, GPIO_NUM_36, GPIO_NUM_35, GPIO_NUM_37, GPIO_NUM_NC};
  }

  /// Get the published SPI microSD pin mapping for the board.
  /// \return MicroSD pin mapping.
  static constexpr SdCardPins sd_card_pins() {
    return {GPIO_NUM_39, GPIO_NUM_40, GPIO_NUM_38, GPIO_NUM_41};
  }

  /// Get the published RS-485 pin mapping for the board.
  /// \return RS-485 pin mapping.
  static constexpr Rs485Pins rs485_pins() { return {GPIO_NUM_2, GPIO_NUM_1, GPIO_NUM_42}; }

  /// Get the published external expansion GPIO mapping for the board.
  /// \return External GPIO mapping.
  static constexpr ExternalPins external_pins() {
    return {GPIO_NUM_10, GPIO_NUM_11, GPIO_NUM_12, GPIO_NUM_13, GPIO_NUM_14, GPIO_NUM_21};
  }

  /// Get the internal I2C bus used for touch and board peripherals.
  /// \return Reference to the internal I2C instance.
  I2c &internal_i2c() { return internal_i2c_; }
  /// Get the interrupt manager used by the BSP.
  /// \return Reference to the interrupt manager.
  espp::Interrupt &interrupts() { return interrupts_; }

  /// Initialize the touch controller and optional interrupt-driven callback.
  /// \param callback Callback invoked when touch data changes.
  /// \return True if touch support was initialized, false otherwise.
  bool initialize_touch(const touch_callback_t &callback = nullptr);
  /// Get the LVGL touch input wrapper created by initialize_display().
  /// \return Shared pointer to the touchpad input wrapper, or nullptr if not initialized.
  std::shared_ptr<TouchpadInput> touchpad_input() const { return touchpad_input_; }
  /// Get the most recently cached touch data.
  /// \return Latest cached touchpad data.
  TouchpadData touchpad_data() const;
  /// Read the cached touch data using the signature expected by TouchpadInput.
  /// \param num_touch_points Filled with the number of active touch points.
  /// \param x Filled with the x coordinate of the primary touch point.
  /// \param y Filled with the y coordinate of the primary touch point.
  /// \param btn_state Filled with the button state for LVGL compatibility.
  void touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y, uint8_t *btn_state);
  /// Convert raw touch data into display-oriented coordinates.
  /// \param data Raw cached touch data.
  /// \return Touch data transformed for the current display rotation and inversion settings.
  TouchpadData touchpad_convert(const TouchpadData &data) const;

  /// Initialize the low-level LCD transport and backlight control.
  /// \return True if the LCD interface was initialized, false otherwise.
  bool initialize_lcd();
  /// Initialize the LVGL display wrapper.
  /// \param pixel_buffer_size Display buffer size in pixels.
  /// \return True if the display wrapper was initialized, false otherwise.
  bool initialize_display(size_t pixel_buffer_size = 320 * 40);
  /// Get the high-level LVGL display wrapper.
  /// \return Shared pointer to the display wrapper, or nullptr if not initialized.
  std::shared_ptr<Display<Pixel>> display() const { return display_; }
  /// Get a shared pointer to the low-level display driver.
  /// \return Shared pointer to the display driver, or a typed-null handle if not initialized.
  const std::shared_ptr<DisplayDriver> &display_driver() const { return display_driver_; }
  /// Set the display backlight brightness.
  /// \param brightness Brightness percentage in the range [0, 100].
  void brightness(float brightness);
  /// Get the display backlight brightness.
  /// \return Brightness percentage in the range [0, 100].
  float brightness() const;

  /// Get the number of bytes per pixel used by the panel.
  /// \return Bytes per pixel.
  static constexpr size_t bytes_per_pixel() { return sizeof(Pixel); }
  /// Get the native display width.
  /// \return Width in pixels.
  static constexpr size_t display_width() { return lcd_width_; }
  /// Get the native display height.
  /// \return Height in pixels.
  static constexpr size_t display_height() { return lcd_height_; }
  /// Get the current display width after applying LVGL rotation.
  /// \return Rotated width in pixels.
  size_t rotated_display_width() const;
  /// Get the current display height after applying LVGL rotation.
  /// \return Rotated height in pixels.
  size_t rotated_display_height() const;
  /// Write lines to the LCD using the legacy scanline-oriented transport signature.
  /// \param xs Inclusive start X coordinate.
  /// \param ys Inclusive start Y coordinate.
  /// \param xe Inclusive end X coordinate.
  /// \param ye Inclusive end Y coordinate.
  /// \param data Pointer to pixel payload data.
  /// \param user_data Opaque user data passed by the caller.
  /// \note Blocks until the panel finished reading \p data, so the caller may
  ///       reuse or free it on return. Serialized with the LVGL flush: an LVGL
  ///       flush in flight completes first, and this draw never releases
  ///       LVGL's flush. (Only the LVGL flush, which reaches this through the
  ///       display driver with the FLUSH bit in \p user_data, is left in
  ///       flight.)
  /// \note Must not be called from an ISR.
  void write_lcd_lines(int xs, int ys, int xe, int ye, const uint8_t *data, uint32_t user_data);

  /// How initialize_audio() sets the audio system up: the application's side
  /// of espp::Audio (the board's wiring is filled in by initialize_audio()).
  /// Start from default_audio_config() to keep this board's defaults. The
  /// board has a speaker path only (no microphone): initialize_audio() needs
  /// playback_enabled and fails with recording_enabled.
  /// - sample_rate: the audio sample rate, in Hz
  /// - playback_buffer_size / playback_buffer_caps: the stream play_audio()
  ///   queues into (0: about 67 ms of audio; larger lets one play_audio() call
  ///   queue a whole UI sound)
  /// - playback_task_config: the playback task (recording_task_config is
  ///   unused)
  using AudioConfig = espp::Audio::AppConfig;

  /// The board's default AudioConfig: playback at 44.1 kHz, and the task
  /// "sc01+ audio out" on core 1 with the stack from Kconfig
  /// (SMARTPANLEE_SC01_PLUS_AUDIO_TASK_STACK_SIZE).
  /// \return The default AudioConfig
  static AudioConfig default_audio_config();

  /// Initialize the audio system with the default AudioConfig: playback at
  /// 44.1 kHz
  /// \return true if the audio system was successfully initialized, false otherwise
  bool initialize_audio();

  /// Initialize the audio system (stereo playback to the speaker path on the
  /// board's published I2S pins; volume and mute are applied in software)
  /// \param config The sample rate, the playback buffer and the task
  ///        configuration
  /// \return true if the audio system was successfully initialized, false
  ///         otherwise
  /// \note A failure part way through undoes what was set up before it (the
  ///       I2S channel and its DMA ring, the stream buffer, the task), so the
  ///       call can be retried.
  bool initialize_audio(const AudioConfig &config);

  /// Initialize the audio system at the specified sample rate
  /// \param sample_rate Audio sample rate in Hz.
  /// \return True if audio playback support was initialized, false otherwise.
  [[deprecated("use initialize_audio(const AudioConfig &) instead")]] bool
  initialize_audio(uint32_t sample_rate);

  /// Initialize the audio system using a custom task configuration
  /// \param sample_rate Audio sample rate in Hz.
  /// \param task_config Task configuration for the playback task.
  /// \return True if audio playback support was initialized, false otherwise.
  [[deprecated("use initialize_audio(const AudioConfig &) instead")]] bool
  initialize_audio(uint32_t sample_rate, const espp::Task::BaseConfig &task_config);

  /// Stop the audio system and free what initialize_audio() set up.
  /// Idempotent.
  /// \note The audio methods below may be called from any task meanwhile,
  ///       but initialize_audio() and deinitialize_audio() must not run
  ///       concurrently with each other.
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

  /// Set the audio sample rate. The audio queued for playback is dropped,
  /// since it was for the old rate.
  /// \param sample_rate Audio sample rate in Hz.
  /// \return True on success (false before initialize_audio(): the rate is
  ///         then AudioConfig::sample_rate)
  bool audio_sample_rate(uint32_t sample_rate);
  /// Get the active audio sample rate.
  /// \return Audio sample rate in Hz, or 0 if audio is not initialized.
  uint32_t audio_sample_rate() const;
  /// Get the audio buffer size
  /// \return The size of one playback block, in bytes (1/60 s of audio)
  size_t audio_buffer_size() const;
  /// Mute or unmute speaker playback.
  /// \param mute True to mute playback, false to unmute it.
  /// \note Before initialize_audio() the value is stored and applied when
  ///       playback starts.
  void mute(bool mute);
  /// Query whether speaker playback is muted.
  /// \return True if playback is muted.
  bool is_muted() const;
  /// Set the software playback volume.
  /// \param volume Volume percentage in the range [0, 100].
  /// \note Before initialize_audio() the value is stored and applied when
  ///       playback starts.
  void volume(float volume);
  /// Get the software playback volume.
  /// \return Volume percentage in the range [0, 100].
  float volume() const;
  /// Queue raw PCM audio bytes for playback (16-bit signed stereo samples).
  /// \param data Audio payload to play.
  /// \return The number of bytes actually queued (may be less than the data
  ///         size if the internal stream buffer is full); stream longer data
  ///         by calling repeatedly, advancing by the returned count (or make
  ///         the buffer larger: AudioConfig::playback_buffer_size)
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(std::span<const uint8_t> data);
  /// Queue raw PCM audio bytes for playback (16-bit signed stereo samples).
  /// \param data Pointer to PCM audio bytes.
  /// \param num_bytes Number of bytes to play.
  /// \return The number of bytes actually queued (may be less than \p
  ///         num_bytes if the internal stream buffer is full); stream longer
  ///         data by calling repeatedly, advancing by the returned count (or
  ///         make the buffer larger: AudioConfig::playback_buffer_size)
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(const uint8_t *data, size_t num_bytes);
  /// Drop any queued (not yet played) audio so a subsequent play_audio() starts
  /// immediately instead of waiting behind previously queued sound.
  void clear_audio();

  /// Initialize and mount the optional microSD card with default settings.
  /// \return True if the card was mounted successfully, false otherwise.
  bool initialize_sdcard();
  /// Initialize and mount the optional microSD card with custom settings.
  /// \param config Mount configuration.
  /// \return True if the card was mounted successfully, false otherwise.
  bool initialize_sdcard(const SdCardConfig &config);
  /// Get the microSD card.
  /// \return Pointer to the sdmmc_card_t, or nullptr if not initialized
  /// \note nullptr until initialize_sdcard() succeeded. The card stays valid while
  ///       its volume is unmounted (sdcard_component()->unmount()), e.g. to hand it
  ///       to a USB host through espp::UsbDevice's MSC function.
  sdmmc_card_t *sdcard() const { return sdcard_ ? sdcard_->card() : nullptr; }

  /// Get the SD card component: mount() / unmount() (e.g. to hand the card to a
  /// USB host with the usb_device MSC function), format(), card_info(),
  /// volume_info(), ...
  /// \return The component, or nullptr until initialize_sdcard() succeeded
  espp::SdCard *sdcard_component() const { return sdcard_.get(); }

  /// Check whether the microSD card is initialized and its volume is currently
  /// mounted (false after sdcard_component()->unmount()).
  /// \return True if the card is mounted and available.
  bool is_sd_card_available() const;
  /// Query mounted microSD capacity and free space.
  /// \param size_mb Optional output for total capacity in megabytes.
  /// \param free_mb Optional output for free space in megabytes.
  /// \return True if card information was retrieved successfully, false otherwise.
  bool get_sd_card_info(uint32_t *size_mb, uint32_t *free_mb) const;

protected:
  SmartPanleeSc01Plus();

  static bool panel_io_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                        esp_lcd_panel_io_event_data_t *edata, void *user_ctx);
  bool update_touch();
  void write_command(uint8_t command, std::span<const uint8_t> parameters, uint32_t user_data);

  static constexpr auto internal_i2c_port = I2C_NUM_1;
  static constexpr auto internal_i2c_clock_speed = 400 * 1000;
  static constexpr gpio_num_t internal_i2c_sda = GPIO_NUM_6;
  static constexpr gpio_num_t internal_i2c_scl = GPIO_NUM_5;

  static constexpr size_t lcd_width_ = 320;
  static constexpr size_t lcd_height_ = 480;
  static constexpr int lcd_clock_speed_hz = 40 * 1000 * 1000;
  static constexpr size_t lcd_max_transfer_bytes = lcd_width_ * 40 * sizeof(Pixel);
  static constexpr gpio_num_t lcd_reset_io = GPIO_NUM_4;
  static constexpr gpio_num_t lcd_backlight_io = GPIO_NUM_45;
  static constexpr gpio_num_t lcd_dc_io = GPIO_NUM_0;
  static constexpr gpio_num_t lcd_wr_io = GPIO_NUM_47;
  static constexpr gpio_num_t lcd_cs_io = GPIO_NUM_NC;
  static constexpr gpio_num_t lcd_d0_io = GPIO_NUM_9;
  static constexpr gpio_num_t lcd_d1_io = GPIO_NUM_46;
  static constexpr gpio_num_t lcd_d2_io = GPIO_NUM_3;
  static constexpr gpio_num_t lcd_d3_io = GPIO_NUM_8;
  static constexpr gpio_num_t lcd_d4_io = GPIO_NUM_18;
  static constexpr gpio_num_t lcd_d5_io = GPIO_NUM_17;
  static constexpr gpio_num_t lcd_d6_io = GPIO_NUM_16;
  static constexpr gpio_num_t lcd_d7_io = GPIO_NUM_15;
  static constexpr bool backlight_value = true;
  static constexpr bool invert_colors = true;
  static constexpr auto rotation = espp::DisplayRotation::LANDSCAPE;
  static constexpr bool mirror_x = false;
  static constexpr bool mirror_y = false;
  static constexpr bool swap_xy = false;
  static constexpr bool swap_color_order = true;

  static constexpr bool touch_swap_xy = false;
  static constexpr bool touch_invert_x = false;
  static constexpr bool touch_invert_y = false;
  static constexpr gpio_num_t touch_interrupt = GPIO_NUM_7;

  static constexpr auto i2s_port = I2S_NUM_0;

  I2c internal_i2c_{I2c::Config{.port = internal_i2c_port,
                                .sda_io_num = internal_i2c_sda,
                                .scl_io_num = internal_i2c_scl,
                                .sda_pullup_en = GPIO_PULLUP_ENABLE,
                                .scl_pullup_en = GPIO_PULLUP_ENABLE,
                                .clk_speed = internal_i2c_clock_speed}};

  espp::Interrupt::PinConfig touch_interrupt_pin_{.gpio_num = touch_interrupt,
                                                  .callback =
                                                      [this](const auto &event) {
                                                        if (!event.active) {
                                                          return;
                                                        }
                                                        if (update_touch() && touch_callback_) {
                                                          touch_callback_(touchpad_data());
                                                        }
                                                      },
                                                  .active_level = espp::Interrupt::ActiveLevel::LOW,
                                                  .interrupt_type =
                                                      espp::Interrupt::Type::FALLING_EDGE,
                                                  .pullup_enabled = true};

  espp::Interrupt interrupts_{
      {.interrupts = {},
       .task_config = {.name = "sc01+ interrupts",
                       .stack_size_bytes = CONFIG_SMARTPANLEE_SC01_PLUS_INTERRUPT_STACK_SIZE,
                       .priority = CONFIG_SMARTPANLEE_SC01_PLUS_INTERRUPT_PRIORITY,
                       .core_id = CONFIG_SMARTPANLEE_SC01_PLUS_INTERRUPT_CORE_ID}}};

  std::shared_ptr<I2c::Device<uint8_t>> touch_i2c_device_;
  std::shared_ptr<TouchDriver> touch_driver_;
  std::shared_ptr<TouchpadInput> touchpad_input_;
  mutable std::recursive_mutex touchpad_data_mutex_;
  TouchpadData touchpad_data_;
  touch_callback_t touch_callback_{nullptr};

  // Serializes the panel's draws (the LVGL flush and write_lcd_lines()) and
  // attributes each i80 color-transfer-done callback to the draw that issued
  // it, so only LVGL's own flush completion calls lv_display_flush_ready().
  // Declared before display_ (and everything else that can call into it) so
  // it is destroyed after them: the LVGL task and a late transfer-done ISR
  // must never see its mutex / semaphore deleted.
  LcdTransferGate lcd_transfer_gate_{
      [](void *disp) { lv_display_flush_ready(static_cast<lv_display_t *>(disp)); }};
  // The LVGL display being flushed, recorded by the flush callback (the
  // display driver hands write_lcd_lines() only a FLUSH flag, not the display).
  std::atomic<lv_display_t *> flush_display_{nullptr};
  std::shared_ptr<Display<Pixel>> display_;
  std::shared_ptr<DisplayDriver> display_driver_{static_cast<DisplayDriver *>(nullptr)};
  std::shared_ptr<Led> backlight_;
  std::vector<Led::ChannelConfig> backlight_channel_configs_;
  esp_lcd_i80_bus_handle_t lcd_bus_{nullptr};
  esp_lcd_panel_io_handle_t panel_io_{nullptr};

  // Audio (espp::Audio, created by initialize_audio()). atomic: the
  // forwarders may run on any task while initialize_audio() /
  // deinitialize_audio() publish / unpublish it
  std::atomic<std::shared_ptr<espp::Audio>> audio_;
  // the settings, kept across initialize_audio() / deinitialize_audio() and
  // passed to espp::Audio as its initial values
  std::atomic<float> volume_{50.0f};
  std::atomic<bool> mute_{false};

  std::unique_ptr<espp::SdCard> sdcard_;
};
} // namespace espp
