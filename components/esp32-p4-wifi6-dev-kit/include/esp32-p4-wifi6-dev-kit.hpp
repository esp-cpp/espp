#pragma once

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <vector>

#include <sdkconfig.h>

#include <driver/gpio.h>
#include <driver/i2s_std.h>
#include <driver/sdmmc_host.h>
#include <esp_netif.h>

#include <esp_lcd_mipi_dsi.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>

#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>

#include "audio.hpp"
#include "base_component.hpp"
#include "display.hpp"
#include "display_drivers.hpp"
#include "ek79007.hpp"
#include "es8311_codec.hpp"
#include "ethernet.hpp"
#include "gt911.hpp"
#include "i2c.hpp"
#include "ili9881.hpp"
#include "interrupt.hpp"
#include "jd9365.hpp"
#include "lcd_transfer_gate.hpp"
#include "sdcard.hpp"
#include "task.hpp"
#include "touchpad_input.hpp"

namespace espp {
/// @brief Board Support Package (BSP) for the Waveshare ESP32-P4-WIFI6-DEV-KIT board.
///
/// The ESP32-P4-WIFI6-DEV-KIT is an ESP32-P4NRW32 (32 MB stacked PSRAM; 16 MB
/// NOR flash per the product page, though the wiki self-contradicts on 16 vs
/// 32 MB - unverified on hardware) multimedia development board with an
/// onboard ESP32-C6
/// co-processor that provides Wi-Fi 6 / Bluetooth 5 (LE) over SDIO
/// (ESP-Hosted). This class provides a singleton interface to the board's
/// peripherals:
/// - 10/100 Ethernet via the ESP32-P4 internal EMAC and an IP101GRI RMII PHY
///   (RJ45 with an optional external PoE-module header).
/// - MIPI-DSI display (JD9365 10.1" by default, or ILI9881C 10.1" / EK79007 7",
///   selected via Kconfig) with a GT911 capacitive-touch controller.
/// - MIPI-CSI camera (esp_video / V4L2 capture pipeline; OV5647 by default).
/// - microSD / TF card over 4-bit SDMMC.
/// - ES8311 audio codec (+ NS4150B amplifier) for speaker output and microphone
///   input over I2S, plus a 3.5 mm headphone jack.
///
/// The ES8311 codec, GT911 touch, and camera SCCB share a single internal I2C
/// bus (\ref internal_i2c()). The Ethernet bring-up is delegated to the reusable
/// espp::Ethernet component; this BSP supplies the board-specific pin mappings.
///
/// Wi-Fi / Bluetooth are NOT initialized by this BSP: the ESP32-C6 runs the
/// ESP-Hosted slave firmware and is used from the ESP32-P4 through the
/// `espressif/esp_hosted` + `espressif/esp_wifi_remote` managed components,
/// after which the standard `esp_wifi` API works unchanged (see the example
/// README). The C6 connects to the P4 over SDIO (the espp c6_sdio_* pin
/// constants below, which match the ESP-Hosted defaults for the ESP32-P4).
///
/// \note The board's RTC is the ESP32-P4's internal RTC (the on-board connector
///       is only a coin-cell backup for it); use the standard C/ESP-IDF time
///       APIs rather than a dedicated RTC driver.
///
/// \note The headphone jack has a hardware detect switch: inserting headphones
///       gates off the NS4150B speaker amplifier (the PA-enable GPIO is ANDed
///       with the headphone-detect signal on the board), so no software action
///       is needed to switch between speaker and headphones.
///
/// \note The BOOT button is on GPIO35, which is also RMII TXD1, so it cannot be
///       used as a user button while Ethernet is active (and is therefore not
///       exposed by this BSP).
///
/// RMII pin mapping (ESP32-P4 routable EMAC pins). REF_CLK carries a 50 MHz
/// reference clock (25 MHz crystal &times;2):
///
/// <table>
/// <tr><th>Signal</th><th>GPIO</th></tr>
/// <tr><td>REF_CLK</td><td>50</td></tr>
/// <tr><td>TX_EN</td><td>49</td></tr>
/// <tr><td>TXD0</td><td>34</td></tr>
/// <tr><td>TXD1</td><td>35</td></tr>
/// <tr><td>CRS_DV</td><td>28</td></tr>
/// <tr><td>RXD0</td><td>29</td></tr>
/// <tr><td>RXD1</td><td>30</td></tr>
/// <tr><td>MDC</td><td>31</td></tr>
/// <tr><td>MDIO</td><td>52</td></tr>
/// <tr><td>PHY_RST</td><td>51</td></tr>
/// </table>
///
/// ESP32-P4 &harr; ESP32-C6 SDIO link (ESP-Hosted; matches the esp_hosted
/// SDIO defaults for the ESP32-P4):
///
/// <table>
/// <tr><th>Signal</th><th>GPIO</th></tr>
/// <tr><td>SDIO CLK</td><td>18</td></tr>
/// <tr><td>SDIO CMD</td><td>19</td></tr>
/// <tr><td>SDIO D0</td><td>14</td></tr>
/// <tr><td>SDIO D1</td><td>15</td></tr>
/// <tr><td>SDIO D2</td><td>16</td></tr>
/// <tr><td>SDIO D3</td><td>17</td></tr>
/// <tr><td>C6 CHIP_PU (reset)</td><td>54</td></tr>
/// </table>
///
/// The class is a singleton and can be accessed via get().
///
/// \section esp32_p4_wifi6_dev_kit_example Example
/// \snippet esp32_p4_wifi6_dev_kit_example.cpp esp32 p4 wifi6 dev kit example
class Esp32P4Wifi6DevKit : public BaseComponent {
public:
  /// Callback invoked (SERVER mode only) each time the DHCP server assigns an
  /// IP address to a connected client.
  using client_ip_callback_t = std::function<void(esp_ip4_addr_t ip, std::array<uint8_t, 6> mac)>;

  /// Callback invoked when the Ethernet link state changes or the IP is lost.
  /// \note Runs in the ESP-IDF event-loop task context — return quickly, do not block.
  using EthernetLinkCallback = std::function<void()>;

  /// Callback invoked when the interface obtains an IPv4 address.
  /// \note Runs in the ESP-IDF event-loop task context — return quickly, do not block.
  using EthernetIpCallback = std::function<void(esp_ip4_addr_t ip)>;

  /// DHCP operating mode for the Ethernet interface.
  enum class DhcpMode {
    CLIENT, ///< DHCP client — acquire an IP from an upstream server (default).
    SERVER, ///< DHCP server — assign IPs to hosts connected to this interface.
  };

  /// Static IP configuration used when operating as a DHCP server.
  /// Leave \c ip_info zero-initialised to use the built-in defaults
  /// (192.168.4.1 / 255.255.255.0 / gw 192.168.4.1).
  struct ServerConfig {
    esp_netif_ip_info_t ip_info{};                    ///< zero-initialised → 192.168.4.1/24
    client_ip_callback_t on_client_assigned{nullptr}; ///< Called for each assigned client IP.
  };

  /// Configuration for the Ethernet interface.
  struct EthernetConfig {
    DhcpMode mode{DhcpMode::CLIENT};            ///< DHCP operating mode.
    ServerConfig server_config{};               ///< Only used when mode == SERVER.
    EthernetLinkCallback on_link_up{nullptr};   ///< Physical link came up.
    EthernetLinkCallback on_link_down{nullptr}; ///< Physical link went down.
    EthernetIpCallback on_got_ip{nullptr};      ///< Interface obtained an IPv4 address.
    EthernetLinkCallback on_lost_ip{nullptr};   ///< Interface lost its IPv4 address.
  };

  /// @brief Access the singleton instance.
  static Esp32P4Wifi6DevKit &get() {
    static Esp32P4Wifi6DevKit instance;
    return instance;
  }

  Esp32P4Wifi6DevKit(const Esp32P4Wifi6DevKit &) = delete;
  Esp32P4Wifi6DevKit &operator=(const Esp32P4Wifi6DevKit &) = delete;
  Esp32P4Wifi6DevKit(Esp32P4Wifi6DevKit &&) = delete;
  Esp32P4Wifi6DevKit &operator=(Esp32P4Wifi6DevKit &&) = delete;

  /// Alias for the pixel type used by the display
  using Pixel = lv_color16_t;

  /// Alias for the low-level display driver interface
  using DisplayDriver = espp::display_drivers::Controller;

  /// Alias for the GT911 touch controller
  using TouchDriver = espp::Gt911;

  /// Alias for the touchpad data
  using TouchpadData = espp::TouchpadData;

  /// Alias for the touch callback when touch events are received
  using touch_callback_t = std::function<void(const TouchpadData &)>;

  /// Enum for the display controller type (selected via Kconfig)
  enum class DisplayController { UNKNOWN, EK79007, ILI9881C, JD9365 };

  /// Default touch INT GPIO used by initialize_touch(). GPIO_NUM_NC means the
  /// GT911 is polled; if interrupt-driven touch is enabled via Kconfig this is
  /// the configured GPIO (CONFIG_ESP32_P4_WIFI6_DEV_KIT_TOUCH_INTERRUPT_GPIO).
#if CONFIG_ESP32_P4_WIFI6_DEV_KIT_TOUCH_INTERRUPT
  static constexpr gpio_num_t touch_interrupt_default =
      static_cast<gpio_num_t>(CONFIG_ESP32_P4_WIFI6_DEV_KIT_TOUCH_INTERRUPT_GPIO);
#else
  static constexpr gpio_num_t touch_interrupt_default = GPIO_NUM_NC;
#endif

  /////////////////////////////////////////////////////////////////////////////
  // ESP32-C6 (Wi-Fi 6 / BT5 co-processor, ESP-Hosted over SDIO)
  /////////////////////////////////////////////////////////////////////////////
  // The BSP does not bring up Wi-Fi itself; add the espressif/esp_hosted and
  // espressif/esp_wifi_remote managed components and use the standard esp_wifi
  // API (see the example README). These constants document the board wiring and
  // match the esp_hosted SDIO defaults for the ESP32-P4.
  static constexpr gpio_num_t c6_sdio_clk_io = GPIO_NUM_18; ///< SDIO CLK to the ESP32-C6
  static constexpr gpio_num_t c6_sdio_cmd_io = GPIO_NUM_19; ///< SDIO CMD to the ESP32-C6
  static constexpr gpio_num_t c6_sdio_d0_io = GPIO_NUM_14;  ///< SDIO D0 to the ESP32-C6
  static constexpr gpio_num_t c6_sdio_d1_io = GPIO_NUM_15;  ///< SDIO D1 to the ESP32-C6
  static constexpr gpio_num_t c6_sdio_d2_io = GPIO_NUM_16;  ///< SDIO D2 to the ESP32-C6
  static constexpr gpio_num_t c6_sdio_d3_io = GPIO_NUM_17;  ///< SDIO D3 to the ESP32-C6
  static constexpr gpio_num_t c6_reset_io = GPIO_NUM_54;    ///< ESP32-C6 CHIP_PU (reset)

  /// Get a reference to the internal I2C bus
  /// \return A reference to the internal I2C bus
  /// \note Shared by the ES8311 audio codec, the GT911 touch controller, and
  ///       (on this pinout) the camera SCCB
  I2c &internal_i2c() { return internal_i2c_; }

  /// Get a reference to the interrupts
  /// \return A reference to the interrupts
  espp::Interrupt &interrupts() { return interrupts_; }

  /// Get the display controller type for the configured panel
  /// \return The display controller type
  DisplayController get_display_controller() const { return display_controller_; }

  /// Get a string name for the configured display controller
  /// \return String name of the controller
  const char *get_display_controller_name() const {
    switch (display_controller_) {
    case DisplayController::EK79007:
      return "EK79007";
    case DisplayController::ILI9881C:
      return "ILI9881C";
    case DisplayController::JD9365:
      return "JD9365";
    default:
      return "Unknown";
    }
  }

  /////////////////////////////////////////////////////////////////////////////
  // Display & Touchpad
  /////////////////////////////////////////////////////////////////////////////

  /// Initialize the LCD (MIPI-DSI + configured panel driver)
  /// \return true if the LCD was successfully initialized, false otherwise
  bool initialize_lcd();

  /// Initialize the LVGL display
  /// \param pixel_buffer_size The size of the pixel buffer, in pixels. If 0, a
  ///        default based on the configured panel width is used.
  /// \return true if the display was successfully initialized, false otherwise
  /// \note The LVGL display (and its draw / rotation buffers) is created
  ///       exactly once. Once this has succeeded, a GUI task may be calling
  ///       the flush callback concurrently, so subsequent calls do not resize
  ///       or reallocate anything: they warn and return true. To change the
  ///       pixel buffer size, do so before (i.e. on) the first call.
  bool initialize_display(size_t pixel_buffer_size = 0);

  /// Initialize the GT911 multi-touch controller
  /// \param callback The touchpad callback
  /// \param interrupt_pin GPIO wired to the GT911 touch INT pin. If GPIO_NUM_NC
  ///        (the default), the GT911 is polled in a task. If a valid GPIO is
  ///        provided, touch is read from a GPIO interrupt on that pin instead.
  /// \return true if the touchpad was successfully initialized, false otherwise
  /// \note On the ESP32-P4-WIFI6-DEV-KIT the GT911 reset and INT pins are not routed to
  ///       the ESP32-P4, so touch is polled by default.
  bool initialize_touch(const touch_callback_t &callback = nullptr,
                        gpio_num_t interrupt_pin = touch_interrupt_default);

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

  /// Get the touchpad data for LVGL integration
  /// \param num_touch_points The number of touch points
  /// \param x The x coordinate
  /// \param y The y coordinate
  /// \param btn_state The button state (0 = released, 1 = pressed)
  void touchpad_read(uint8_t *num_touch_points, uint16_t *x, uint16_t *y, uint8_t *btn_state);

  /// Convert touchpad data from raw reading to display coordinates
  /// \param data The touchpad data to convert
  /// \return The converted touchpad data
  TouchpadData touchpad_convert(const TouchpadData &data) const;

  /// Set the display brightness
  /// \param brightness The brightness as a percentage (0-100)
  /// \note The ESP32-P4-WIFI6-DEV-KIT has no backlight GPIO. On the 10.1" JD9365 panel
  ///       the backlight is driven by an on-board I2C controller (addr 0x45)
  ///       and this call writes it; on other panels the value is stored but
  ///       not applied to hardware (see the source for details).
  void brightness(float brightness);

  /// Get the display brightness
  /// \return The brightness as a percentage (0-100)
  float brightness() const;

  /// Get the display width in pixels (of the configured panel)
  /// \return The display width in pixels
  size_t display_width() const { return display_width_; }

  /// Get the display height in pixels (of the configured panel)
  /// \return The display height in pixels
  size_t display_height() const { return display_height_; }

  /// Get the display width in pixels, according to the current orientation
  size_t rotated_display_width() const;

  /// Get the display height in pixels, according to the current orientation
  size_t rotated_display_height() const;

  /// Get a shared pointer to the low-level display driver
  /// \return A shared pointer to the display driver
  const std::shared_ptr<DisplayDriver> &display_driver() const { return display_driver_; }

  /// Write lines to the LCD
  /// \param xs Start column (inclusive)
  /// \param ys Start row (inclusive)
  /// \param xe End column (inclusive)
  /// \param ye End row (inclusive)
  /// \param data RGB565 pixels of the region, row-major and tightly packed
  /// \param user_data Unused
  /// \note Blocks until the panel finished reading \p data (the copy into the
  ///       frame buffer completed), so the caller may reuse or free it on
  ///       return. Serialized with the LVGL flush: an LVGL flush in flight
  ///       completes first, and this draw never releases LVGL's flush.
  /// \note Must not be called from the LVGL flush or from an ISR.
  void write_lcd_lines(int xs, int ys, int xe, int ye, const uint8_t *data, uint32_t user_data);

  /// Initialize the Ethernet interface (EMAC + IP101GRI RMII PHY).
  /// \param config Ethernet configuration (DHCP mode, callbacks). All fields
  ///        have defaults, so \c EthernetConfig{} gives a plain DHCP client.
  /// \return True if Ethernet was successfully initialized and started.
  bool initialize_ethernet(const EthernetConfig &config);

  /// Initialize Ethernet with default configuration (DHCP client).
  /// \return True if Ethernet was successfully initialized and started.
  bool initialize_ethernet();

  /// \return True if the interface is connected with a valid IP.
  bool is_ethernet_connected() const { return ethernet_ && ethernet_->is_connected(); }

  /// \return The most recently acquired IPv4 address (0 if none).
  esp_ip4_addr_t ethernet_ip() const { return ethernet_ ? ethernet_->ip() : esp_ip4_addr_t{}; }

  /////////////////////////////////////////////////////////////////////////////
  // Audio System (ES8311 + NS4150B)
  /////////////////////////////////////////////////////////////////////////////

  /// How initialize_audio() sets the audio system up: the application's side of
  /// espp::Audio (the board's wiring is filled in by initialize_audio()). Start
  /// from default_audio_config() to keep this board's defaults.
  /// - sample_rate: The audio sample rate, in Hz: 8000, 11025, 16000, 22050,
  ///   24000, 32000, 44100 or 48000 (the ES8311's clock coefficients)
  /// - playback_enabled: Set up playback: the I2S TX channel, the ES8311 DAC,
  ///   the speaker and the playback task. Without it play_audio() queues
  ///   nothing.
  /// - recording_enabled: Set up recording: the I2S RX channel, the ES8311 ADC
  ///   (the onboard microphone) and the microphone task. Without it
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
  /// tasks "wifi6 audio out" / "wifi6 audio in" with this board's stack,
  /// priority and core.
  /// \return The default AudioConfig
  static AudioConfig default_audio_config();

  /// Initialize the audio system with the default AudioConfig: ES8311
  /// playback and recording at 48 kHz
  /// \return true if the audio system was successfully initialized, false otherwise
  bool initialize_audio();

  /// Initialize the audio system (ES8311 codec + NS4150B amplifier)
  /// \param config The sample rate, which directions to set up, the playback
  ///        buffer and the task configuration
  /// \return true if the audio system was successfully initialized, false
  ///         otherwise (also when neither playback nor recording is enabled,
  ///         or the sample rate is not one the ES8311 supports)
  /// \note A failure part way through undoes what was set up before it (the
  ///       I2S channels and their DMA rings, the stream buffer, the tasks, the
  ///       codec), so the call can be retried.
  bool initialize_audio(const AudioConfig &config);

  /// Initialize the audio system (ES8311 codec) for playback
  /// \param sample_rate The audio sample rate in Hz
  /// \param task_config The task configuration for the audio task
  /// \return true if the audio system was successfully initialized
  /// \note Sets up playback only, as before; initialize_microphone() adds
  ///       recording.
  [[deprecated("use initialize_audio(const AudioConfig &) instead")]] bool initialize_audio(
      uint32_t sample_rate,
      const espp::Task::BaseConfig &task_config = {
          .name = "wifi6 audio", .stack_size_bytes = 8192, .priority = 20, .core_id = 0});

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

  /// Enable or disable the speaker amplifier (NS4150B)
  /// \param enable True to enable, false to disable
  /// \note initialize_audio() enables it when playback is set up.
  void enable_audio(bool enable);

  /// Enable or disable the speaker amplifier (NS4150B)
  /// \param enable True to enable the amplifier, false to disable
  [[deprecated("use enable_audio() instead")]] void set_speaker_enabled(bool enable);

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

  /// Set the audio sample rate (the I2S clocks and the codec). The audio
  /// queued for playback is dropped, since it was for the old rate.
  /// \param sample_rate The audio sample rate, in Hz
  /// \return True on success (false before initialize_audio(), or if the
  ///         ES8311 does not support the rate: the previous rate is kept)
  bool audio_sample_rate(uint32_t sample_rate);

  /// Get the audio buffer size
  /// \return The size of one playback block, in bytes (1/60 s of audio)
  size_t audio_buffer_size() const;

  /// Play audio data
  /// \param data The audio data to play (16-bit signed mono samples)
  /// \param num_bytes The number of bytes to play
  /// \return The number of bytes actually queued (may be less than \p
  ///         num_bytes if the internal stream buffer is full)
  /// \note This function is non-blocking and queues the data for the audio
  ///       task to play; to stream data larger than the internal buffer,
  ///       call it repeatedly, advancing by the returned number of bytes
  ///       (or make the buffer larger: AudioConfig::playback_buffer_size)
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(const uint8_t *data, size_t num_bytes);

  /// Play audio data
  /// \param data The audio data to play (16-bit signed mono samples)
  /// \return The number of bytes actually queued (may be less than the data
  ///         size if the internal stream buffer is full)
  /// \note This function is non-blocking and queues the data for the audio
  ///       task to play; to stream data larger than the internal buffer,
  ///       call it repeatedly, advancing by the returned number of bytes
  ///       (or make the buffer larger: AudioConfig::playback_buffer_size)
  /// \note Must be called from task context, not from an ISR.
  size_t play_audio(std::span<const uint8_t> data);

  /// Drop any queued (not yet played) audio so a subsequent play_audio() starts
  /// immediately instead of waiting behind previously queued sound. Useful for
  /// UI sounds where a new event should restart the sound for maximum
  /// responsiveness.
  void clear_audio();

  /// Start recording audio
  /// \param callback Function to call with recorded audio data: 16-bit
  ///        signed mono samples (the onboard microphone, through the
  ///        ES8311's ADC) at audio_sample_rate()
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

  /// Initialize the microphone and start delivering audio data to the
  /// provided callback
  /// \param callback The callback to call with recorded audio data (16-bit
  ///        signed mono samples at audio_sample_rate())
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
                        const espp::Task::BaseConfig &task_config = {
                            .name = "microphone", .stack_size_bytes = 4096, .priority = 10});

  /// Set the microphone volume
  /// \param volume The volume as a percentage (0 - 100), mapped onto the
  ///        ES8311 analog microphone gain range (0 dB - +42 dB)
  /// \note Before initialize_audio() (or without recording) the value is
  ///       stored and applied when recording starts.
  void microphone_volume(float volume);

  /// Get the microphone volume
  /// \return The microphone volume as a percentage (0 - 100)
  float microphone_volume() const;

  /////////////////////////////////////////////////////////////////////////////
  // Camera (MIPI-CSI, OV5647)
  /////////////////////////////////////////////////////////////////////////////

  /// Alias for the camera frame callback. Called from the camera task with each
  /// captured frame: \p data is the pixel buffer (RGB565, \p width x \p height),
  /// valid only for the duration of the callback, and \p length is its size in
  /// bytes. Copy the data if it needs to outlive the call.
  using camera_frame_callback_t =
      std::function<void(const uint8_t *data, int width, int height, size_t length)>;

  /// Initialize the on-board MIPI-CSI camera and start streaming frames.
  ///
  /// Brings up the ESP32-P4 camera pipeline (MIPI-CSI receiver + ISP + sensor)
  /// through esp_video (V4L2) and starts a task that delivers each captured
  /// RGB565 frame to \p callback. The camera sensor's SCCB shares the internal
  /// I2C bus (SDA=7/SCL=8), so no second I2C master is created on those pins.
  ///
  /// \param callback Function called from the camera task with each RGB565
  ///        frame (see camera_frame_callback_t). Keep it quick and non-blocking.
  /// \param task_config The configuration for the camera task
  /// \return true if the camera was successfully initialized and streaming
  /// \note The camera reset / power-down lines are not routed to the ESP32-P4 on
  ///       this board (RPi-style CSI connector); the sensor free-runs (esp_video
  ///       handles CSI/ISP/LDO). Unlike the M5Stack Tab5 there is no IO expander
  ///       to pulse the camera reset. The callback runs in the camera task's
  ///       context.
  /// \note After a stop_camera() from the frame callback (or a fatal capture
  ///       error) the camera task tears the pipeline down itself before it
  ///       exits; calling this from another context waits for that teardown
  ///       and then initializes afresh. Because that teardown (including
  ///       esp_video_deinit()) runs on the camera task, \p task_config must
  ///       leave stack room for it as well as for the callback.
  bool initialize_camera(const camera_frame_callback_t &callback,
                         const espp::Task::BaseConfig &task_config = {.name = "p4_wifi6_camera",
                                                                      .stack_size_bytes = 6144,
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

  /////////////////////////////////////////////////////////////////////////////
  // uSD / TF Card (4-bit SDMMC)
  /////////////////////////////////////////////////////////////////////////////

  /// Mount point for the uSD card filesystem.
  static constexpr char mount_point[] = "/sdcard";

  /// Configuration for the uSD card.
  struct SdCardConfig {
    bool format_if_mount_failed = false;    ///< Format the card if the mount fails.
    int max_files = 5;                      ///< Maximum number of open files.
    size_t allocation_unit_size = 2 * 1024; ///< FAT allocation unit size in bytes.
  };

  /// Initialize the microSD / TF card (4-bit SDMMC, powered by the on-chip LDO).
  /// \param config Configuration for the uSD card.
  /// \return True if the card was successfully mounted at \c mount_point.
  bool initialize_sdcard(const SdCardConfig &config);

  /// \return True if the SD card is initialized and its volume is currently
  ///         mounted (false after sdcard_component()->unmount()).
  bool is_sd_card_available() const { return sdcard_ && sdcard_->is_mounted(); }

  /// \return The SDMMC card handle, or nullptr if not initialized.
  /// \note nullptr until initialize_sdcard() succeeded. The card stays valid while
  ///       its volume is unmounted (sdcard_component()->unmount()), e.g. to hand it
  ///       to a USB host through espp::UsbDevice's MSC function.
  sdmmc_card_t *sdcard() const { return sdcard_ ? sdcard_->card() : nullptr; }

  /// Get the SD card component: mount() / unmount() (e.g. to hand the card to a
  /// USB host with the usb_device MSC function), format(), card_info(),
  /// volume_info(), ...
  /// \return The component, or nullptr until initialize_sdcard() succeeded
  espp::SdCard *sdcard_component() const { return sdcard_.get(); }

  /// Get total/free space of the mounted card.
  /// \param size_mb Optional out: total size in MB.
  /// \param free_mb Optional out: free space in MB.
  /// \return True if the info was retrieved.
  bool get_sd_card_info(uint32_t *size_mb, uint32_t *free_mb) const;

protected:
  Esp32P4Wifi6DevKit();

  bool update_touch();

  /////////////////////////////////////////////////////////////////////////////
  // Display geometry / per-panel parameters
  /////////////////////////////////////////////////////////////////////////////
  // Per-panel parameters (geometry, DPI clock, and the DPI video timing porches).
  // The active panel is selected via Kconfig. On the ESP32-P4-WIFI6-DEV-KIT all
  // supported panels are reset over DSI (no reset GPIO) and none has a backlight
  // GPIO (the backlight is driven by an on-board I2C controller), so
  // backlight_io and reset_io are GPIO_NUM_NC for all of them.
  struct PanelParams {
    size_t width;
    size_t height;
    int dpi_clock_freq_mhz;
    int lane_bitrate_mbps;
    gpio_num_t backlight_io;
    gpio_num_t reset_io;
    int hsync_pulse_width, hsync_back_porch, hsync_front_porch;
    int vsync_pulse_width, vsync_back_porch, vsync_front_porch;
  };
  // EK79007 7" 1024x600 (reset over DSI, no backlight GPIO)
  static constexpr PanelParams EK79007_PARAMS{1024, 600, 52,  900, GPIO_NUM_NC, GPIO_NUM_NC,
                                              10,   160, 160, 1,   23,          12};
  // ILI9881C 10.1" 800x1280 (hsync: pulse=40, back=140, front=40; reset over DSI)
  static constexpr PanelParams ILI9881C_PARAMS{800, 1280, 80, 1500, GPIO_NUM_NC, GPIO_NUM_NC,
                                               40,  140,  40, 4,    16,          16};
  // JD9365 10.1" 800x1280 (the panel Waveshare sells for this board; reset over
  // DSI, no backlight GPIO). Timing matches Waveshare's
  // JD9365_800_1280_PANEL_60HZ_DPI_CONFIG vendor timing.
  static constexpr PanelParams JD9365_PARAMS{800, 1280, 80, 1500, GPIO_NUM_NC, GPIO_NUM_NC,
                                             20,  20,   40, 4,    10,          30};

#if CONFIG_ESP32_P4_WIFI6_DEV_KIT_DISPLAY_EK79007
  static constexpr DisplayController default_controller_ = DisplayController::EK79007;
#elif CONFIG_ESP32_P4_WIFI6_DEV_KIT_DISPLAY_ILI9881C
  static constexpr DisplayController default_controller_ = DisplayController::ILI9881C;
#else
  static constexpr DisplayController default_controller_ = DisplayController::JD9365;
#endif

  // Runtime display geometry, set from the configured panel.
  PanelParams panel_params_{default_controller_ == DisplayController::ILI9881C  ? ILI9881C_PARAMS
                            : default_controller_ == DisplayController::EK79007 ? EK79007_PARAMS
                                                                                : JD9365_PARAMS};
  size_t display_width_{panel_params_.width};
  size_t display_height_{panel_params_.height};

  /// Apply the parameters (geometry/timing) for the given controller.
  void apply_panel_params(DisplayController controller);

  // MIPI-DSI common parameters. The ESP32-P4-WIFI6-DEV-KIT wires 2 DSI data lanes and
  // powers the DSI PHY from the on-chip LDO channel 3 (VDD_MIPI_DPHY) at 2500 mV.
  static constexpr int mipi_dsi_lanes = 2;
  // DSI HS lane bit rate (Mbps/lane). 900 Mbps matches Espressif's official
  // panel bus configs; using the wrong rate mis-packs the pixel bits on the link.
  static constexpr int mipi_dsi_phy_ldo_channel = 3; // on-chip LDO_VO3 -> VDD_MIPI_DPHY
  static constexpr int mipi_dsi_phy_ldo_voltage_mv = 2500;

  static constexpr bool invert_colors = false;
  static constexpr auto rotation = espp::DisplayRotation::LANDSCAPE;
  static constexpr bool swap_color_order = false;
  // Panel is used in its native orientation; no display mirror/swap.
  static constexpr bool mirror_x = false;
  static constexpr bool mirror_y = false;
  static constexpr bool swap_xy = false;
  // touch -> display coordinate conversion. May need tuning per panel.
  static constexpr bool touch_swap_xy = false;
  static constexpr bool touch_invert_x = false;
  static constexpr bool touch_invert_y = false;

  // Touch (GT911) - interrupt/reset are NOT connected on this board
  static constexpr uint8_t gt911_default_address = 0x5D;
  static constexpr uint8_t gt911_backup_address = 0x14;

  // RMII pin mapping for the ESP32-P4-WIFI6-DEV-KIT (IP101GRI PHY).
  static constexpr int eth_mdc_io = 31;
  static constexpr int eth_mdio_io = 52;
  static constexpr int eth_ref_clk_io = 50;
  static constexpr int eth_phy_reset_gpio = 51;
  static constexpr int eth_phy_addr = 1;
  static constexpr int eth_tx_en_io = 49;
  static constexpr int eth_txd0_io = 34;
  static constexpr int eth_txd1_io = 35;
  static constexpr int eth_crs_dv_io = 28;
  static constexpr int eth_rxd0_io = 29;
  static constexpr int eth_rxd1_io = 30;

  // The board's RMII Ethernet is driven by the reusable espp::Ethernet component.
  std::unique_ptr<espp::Ethernet> ethernet_;

  /////////////////////////////////////////////////////////////////////////////
  // Internal I2C bus (ES8311 codec 0x18; shared with display touch / camera SCCB)
  /////////////////////////////////////////////////////////////////////////////
  static constexpr auto internal_i2c_port = I2C_NUM_0;
  static constexpr auto internal_i2c_clock_speed = 400 * 1000;
  static constexpr gpio_num_t internal_i2c_sda = GPIO_NUM_7;
  static constexpr gpio_num_t internal_i2c_scl = GPIO_NUM_8;

  /////////////////////////////////////////////////////////////////////////////
  // Audio (ES8311 + NS4150B), I2S peripheral
  /////////////////////////////////////////////////////////////////////////////
  static constexpr uint8_t es8311_i2c_address = 0x18;
  static constexpr auto audio_i2s_port = I2S_NUM_0;
  static constexpr gpio_num_t audio_mclk_io = GPIO_NUM_13;      // MCLK
  static constexpr gpio_num_t audio_sclk_io = GPIO_NUM_12;      // BCLK
  static constexpr gpio_num_t audio_lrck_io = GPIO_NUM_10;      // WS/LRCK
  static constexpr gpio_num_t audio_dout_io = GPIO_NUM_9;       // P4 -> codec DSDIN
  static constexpr gpio_num_t audio_din_io = GPIO_NUM_11;       // codec ASDOUT -> P4
  static constexpr gpio_num_t audio_pa_enable_io = GPIO_NUM_53; // NS4150B enable

  // Internal I2C bus (shared by the ES8311 codec)
  I2c internal_i2c_{{.port = internal_i2c_port,
                     .sda_io_num = internal_i2c_sda,
                     .scl_io_num = internal_i2c_scl,
                     .sda_pullup_en = GPIO_PULLUP_ENABLE,
                     .scl_pullup_en = GPIO_PULLUP_ENABLE,
                     .clk_speed = internal_i2c_clock_speed}};

  // Audio (espp::Audio, created by initialize_audio()). atomic: the
  // forwarders may run on any task while initialize_audio() /
  // deinitialize_audio() publish / unpublish it
  std::atomic<std::shared_ptr<espp::Audio>> audio_;
  std::shared_ptr<espp::Es8311Codec> es8311_;
  std::shared_ptr<I2c::Device<uint8_t>> es8311_i2c_device_;
  // the last initialize_audio() configuration (for initialize_microphone())
  AudioConfig audio_config_{};
  // the settings, kept across initialize_audio() / deinitialize_audio() and
  // passed to espp::Audio as its initial values
  std::atomic<float> volume_{50.0f};
  std::atomic<bool> mute_{false};
  // microphone volume (percent), mapped onto the ES8311 analog gain range
  std::atomic<float> mic_volume_{70.0f};

  // microSD (4-bit SDMMC, slot 0, fixed IO-MUX pins). Powered via on-chip LDO_VO4.
  static constexpr int sd_ldo_channel = 4;
  static constexpr gpio_num_t sd_clk_io = GPIO_NUM_43;
  static constexpr gpio_num_t sd_cmd_io = GPIO_NUM_44;
  static constexpr gpio_num_t sd_d0_io = GPIO_NUM_39;
  static constexpr gpio_num_t sd_d1_io = GPIO_NUM_40;
  static constexpr gpio_num_t sd_d2_io = GPIO_NUM_41;
  static constexpr gpio_num_t sd_d3_io = GPIO_NUM_42;

  std::unique_ptr<espp::SdCard> sdcard_;

  /////////////////////////////////////////////////////////////////////////////
  // Interrupts (used by the optional interrupt-driven touch path)
  /////////////////////////////////////////////////////////////////////////////
  espp::Interrupt interrupts_{
      {.interrupts = {},
       .task_config = {.name = "p4-wifi6 interrupts",
                       .stack_size_bytes = CONFIG_ESP32_P4_WIFI6_DEV_KIT_INTERRUPT_STACK_SIZE,
                       .priority = CONFIG_ESP32_P4_WIFI6_DEV_KIT_INTERRUPT_PRIORITY,
                       .core_id = CONFIG_ESP32_P4_WIFI6_DEV_KIT_INTERRUPT_CORE_ID}}};

  /////////////////////////////////////////////////////////////////////////////
  // Touch (GT911) - shares internal_i2c_
  /////////////////////////////////////////////////////////////////////////////
  std::shared_ptr<I2c::Device<uint8_t>> touch_i2c_device_;
  std::shared_ptr<TouchDriver> touch_driver_;
  std::shared_ptr<TouchpadInput> touchpad_input_;
  mutable std::recursive_mutex touchpad_data_mutex_;
  TouchpadData touchpad_data_;
  touch_callback_t touch_callback_{nullptr};
  std::unique_ptr<espp::Task> touch_task_{nullptr};

  /////////////////////////////////////////////////////////////////////////////
  // Display state (MIPI-DSI). NOTE: there is no backlight GPIO / espp::Led on
  // this board; the backlight is driven by an on-board I2C controller. On the
  // 10.1" JD9365 panel brightness() writes that controller (addr 0x45, reg
  // 0x96); on other panels the stored brightness is best-effort only (see
  // src/video.cpp).
  /////////////////////////////////////////////////////////////////////////////
  // On-board I2C backlight controller (10.1" JD9365 panel)
  static constexpr uint8_t backlight_i2c_address = 0x45;
  std::shared_ptr<I2c::Device<uint8_t>> backlight_i2c_device_;
  std::atomic<float> brightness_{100.0f};
  // Serializes the panel's draws (the LVGL flush and write_lcd_lines()) and
  // attributes each DPI transfer-done callback to the draw that issued it, so
  // only LVGL's own flush completion calls lv_display_flush_ready() on the
  // flushed display.
  // Declared before display_ (and everything else that can call into it) so
  // it is destroyed after them: the LVGL task and a late transfer-done ISR
  // must never see its mutex / semaphore deleted.
  LcdTransferGate lcd_transfer_gate_{
      [](void *disp) { lv_display_flush_ready(static_cast<lv_display_t *>(disp)); }};
  std::shared_ptr<Display<Pixel>> display_;
  // Rotation scratch buffer used by flush(). Allocated exactly once, in
  // initialize_display() BEFORE display_ is created (and therefore before any
  // GUI/LVGL task can invoke flush()), and never freed or reallocated after
  // that, so flush() may read it without locking (see initialize_display()'s
  // re-initialization contract).
  uint16_t *rotation_buffer_{nullptr};
  size_t rotation_buffer_px_{0}; // allocated capacity of rotation_buffer_, in pixels
  std::shared_ptr<DisplayDriver> display_driver_{static_cast<DisplayDriver *>(nullptr)};
  struct LcdHandles {
    esp_lcd_dsi_bus_handle_t mipi_dsi_bus{nullptr};
    esp_lcd_panel_io_handle_t io{nullptr};
    esp_lcd_panel_handle_t panel{nullptr};
  } lcd_handles_{};
  // Guards against a second initialize_lcd(): once the DPI panel is
  // streaming, the vendor-command channel can no longer drain (see the
  // note in video.cpp), so re-running init would hang. Idempotent.
  bool lcd_initialized_{false};
  // The configured controller is known from Kconfig at construction, so start
  // from default_controller_ (not UNKNOWN): get_display_controller()/
  // get_display_controller_name() honor their "configured panel" contract even
  // before initialize_lcd() runs apply_panel_params().
  DisplayController display_controller_{default_controller_};

  /////////////////////////////////////////////////////////////////////////////
  // Camera (MIPI-CSI via esp_video / V4L2). Sensor SCCB shares internal_i2c_.
  /////////////////////////////////////////////////////////////////////////////
  bool camera_task_callback(std::mutex &m, std::condition_variable &cv, bool &task_notified);
  // Tear down the capture pipeline (STREAMOFF, munmap, close, esp_video_deinit)
  // and reset the camera state. Idempotent; does NOT touch camera_task_, so it
  // is safe to call from the camera task itself on a fatal capture error
  // (Task::stop() there would self-join).
  void teardown_camera_pipeline();
  // Stop from the camera task itself: mark the stop pending
  // (camera_stop_requested_) and tear the pipeline down; the caller then
  // returns true from camera_task_callback() to exit the task.
  void stop_camera_from_task();
  std::atomic<bool> camera_initialized_{false};
  camera_frame_callback_t camera_callback_{nullptr};
  std::unique_ptr<espp::Task> camera_task_{nullptr};
  // Set while the camera task is stopping on its own: by stop_camera() called
  // from the frame callback (the task cannot join itself, so the task callback
  // observes the flag after the frame callback returns), or by
  // stop_camera_from_task() on a fatal capture error. Either way the camera
  // task tears the pipeline down and exits. The flag stays set until
  // stop_camera() or initialize_camera() from another context has waited for
  // that teardown and reaped the task, so neither acts on the stale state.
  std::atomic<bool> camera_stop_requested_{false};
  int camera_fd_{-1};               // MIPI-CSI capture device (/dev/video0)
  bool camera_video_inited_{false}; // esp_video_init() succeeded (needs deinit)
  // Frame dimensions are atomic: they are written by the owner thread in
  // initialize_camera() and cleared by teardown_camera_pipeline() (which can
  // run on the camera task after a fatal capture error) while other threads
  // read them via camera_width()/camera_height().
  std::atomic<uint16_t> camera_width_{0};
  std::atomic<uint16_t> camera_height_{0};
  static constexpr int CAMERA_BUFFER_COUNT = 2;
  void *camera_buffers_[CAMERA_BUFFER_COUNT]{nullptr, nullptr};
  size_t camera_buffer_sizes_[CAMERA_BUFFER_COUNT]{0, 0};
  int camera_buffer_count_{0}; // buffers VIDIOC_REQBUFS actually allocated

  void flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map);
  // Rotation of the BSP-managed LVGL display (NOT lv_display_get_default(),
  // which may be a different display if the app created its own); falls back to
  // the configured default rotation before initialize_display().
  lv_display_rotation_t current_display_rotation() const;
  static bool notify_lvgl_flush_ready(esp_lcd_panel_handle_t panel,
                                      esp_lcd_dpi_panel_event_data_t *edata, void *user_ctx);

  // DSI command helpers (used by the panel drivers)
  void dsi_write_command(uint8_t cmd, std::span<const uint8_t> params, uint32_t flags);
  void dsi_read_command(uint8_t cmd, std::span<uint8_t> data, uint32_t flags);
}; // class Esp32P4Wifi6DevKit
} // namespace espp
