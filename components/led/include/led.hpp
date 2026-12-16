#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <optional>
#include <vector>

#include "esp_idf_version.h"
#ifndef ESP_IDF_VERSION_VAL
#define ESP_IDF_VERSION_VAL(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#endif
#ifndef ESP_IDF_VERSION
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(0, 0, 0)
#endif

#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "base_component.hpp"
#include "run_on_core.hpp"

namespace espp {
/**
 *  Provides a wrapper around the LEDC peripheral in ESP-IDF which allows for
 *  thread-safe control over one or more channels of LEDs using a simpler API.
 *
 * \section led_ex1 Linear LED Example
 * \snippet led_example.cpp linear led example
 * \section led_ex2 Breathing LED Example
 * \snippet led_example.cpp breathing led example
 */
class Led : public BaseComponent {
public:
  /**
   *  Represents one LED channel.
   */
  struct ChannelConfig {
    size_t gpio;            /**< The GPIO pin the LED is connected to. */
    ledc_channel_t channel; /**< The LEDC channel that you want associated with this LED. */
    ledc_timer_t timer;     /**< The LEDC timer that you want associated with this LED channel. */
    float duty{
        0}; /**< The starting duty cycle (%) [0, 100] that you want the LED channel to have. */
    ledc_mode_t speed_mode{
        LEDC_LOW_SPEED_MODE};  /**< The LEDC speed mode you want for this LED channel. */
    bool output_invert{false}; /**< Whether to invert the GPIO output for this LED channel. */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0) || defined(_DOXYGEN_)
    ledc_sleep_mode_t sleep_mode{
        LEDC_SLEEP_MODE_KEEP_ALIVE}; /**< The LEDC sleep mode you want for this
                                        LED channel. Default is
                                        LEDC_SLEEP_MODE_KEEP_ALIVE which will
                                        keep the LEDC output when the system
                                        enters light sleep. Note that this is
                                        only useful if the LED's clock_config is
                                        set to a clock source which supports
                                        light sleep. */
#endif
  };

  /**
   *  Configuration Struct for the LEDC subsystem including the different LED
   *  channels that should be associated.
   */
  struct Config {
    int isr_core_id = -1; /**< The core to install the LEDC fade function (interrupt) on. If
                            -1, then the LEDC interrupt is installed on the core that this
                            constructor is called on. If 0 or 1, then the LEDC interrupt is
                            installed on the specified core. */
    ledc_timer_t timer;   /**< The LEDC timer that you want associated with the LEDs. */
    size_t frequency_hz;  /**< The frequency that you want to run the PWM hardawre for the LEDs at.
                             @note this is inversely related to the duty resolution configuration. */
    std::vector<ChannelConfig> channels; /**< The LED channels that you want to control. */
    ledc_timer_bit_t duty_resolution{
        LEDC_TIMER_13_BIT}; /**< The resolution of the duty cycle for these LEDs. @note this is
                               inversely related to the frequency configuration. */
    ledc_clk_cfg_t clock_config{
        LEDC_AUTO_CLK}; /**< The LEDC clock configuration you want for these LED channels.
                           @note On chips whose LEDC timers all share one clock source
                           (ESP32-C6, H2, P4, ...), LEDC_AUTO_CLK can pick different
                           sources for timers at different frequencies, and the timer
                           configured second then fails ("timer clock conflict"): give
                           every Led the same explicit clock_config there. */
    ledc_mode_t speed_mode{
        LEDC_LOW_SPEED_MODE}; /**< The LEDC speed mode you want for these LED channels. */
    Logger::Verbosity log_level{Logger::Verbosity::WARN}; /**< Log verbosity for the task.  */
  };

  /**
   * @brief Initialize the LEDC subsystem according to the configuration.
   * @param config The configuration structure for the LEDC subsystem.
   * @note If the timer cannot be configured (e.g. an unreachable frequency /
   *       resolution, or a clock conflict, see Config::clock_config), the
   *       error is logged and every call that changes the LEDs fails (returns
   *       false): see is_valid().
   */
  explicit Led(const Config &config) noexcept;

  /**
   * @brief Whether the LEDC timer was configured.
   * @return True if the constructor configured the timer; false if it failed,
   *         in which case every call that changes the LEDs fails.
   */
  bool is_valid() const { return timer_configured_; }

  /**
   * @brief Stop the LEDs and release their pins.
   * @details Waits for any fade in progress (up to its expected end plus a
   *          second: a fade that has not ended by then, e.g. because its timer
   *          was paused, is stopped and logged), then stops each channel's PWM at
   *          the off level (duty 0, after the channel's output_invert) and
   *          releases its pin: the pin's output is disabled and its
   *          reservation returned, so that the pin is no longer driven by the
   *          LEDC and can be used again (as a plain GPIO, by another
   *          peripheral, or by a new Led). Since the pin is then no longer
   *          driven, its internal pull is set to the off level (pull-down, or
   *          pull-up if output_invert) so that an LED driver, backlight enable
   *          or MOSFET gate on it stays off rather than floating. The timer is
   *          left running, since other channels may share it. The last Led to
   *          be destroyed also uninstalls the LEDC fade service, if a Led
   *          installed it.
   * @note On ESP-IDF >= 6.0 each channel is de-configured; before that (the
   *       LEDC driver cannot de-configure a channel) each pin is released with
   *       gpio_reset_pin(), which enables the pin's pull-up, so on a
   *       non-inverted channel the pin briefly pulls high before its pull is
   *       set to pull-down.
   * @note The internal pulls are weak (tens of kOhm): a load that needs a
   *       defined level should have its own external pull resistor.
   * @warning A fade service that a Led installed (the first Led created
   *          while none was installed) is uninstalled when the last Led is
   *          destroyed, even if other code has since started using it. Code
   *          that uses the LEDC fade functions directly should install the
   *          fade service itself (ledc_fade_func_install) before creating any
   *          Led: a Led then uses it and never uninstalls it.
   */
  ~Led();

  // Each channel's fade-end interrupt holds one of this object's semaphores
  // (deleted by the destructor): a copy would delete them twice, and a move
  // would leave the interrupt with the moved-from object's semaphores.
  Led(const Led &) = delete;
  Led &operator=(const Led &) = delete;
  Led(Led &&) = delete;
  Led &operator=(Led &&) = delete;

  /**
   * @brief Uninstall the fade service, if a Led installed it and no Led
   *        exists.
   * @details Does nothing while any Led exists: uninstalling the fade service
   *          frees every channel's fade state, including the fade-end
   *          callback each Led registered, so a live Led's next fade would
   *          never finish and its next call (or its destructor) would block
   *          forever, even if the fade service were installed again.
   * @note The last Led to be destroyed already uninstalls the fade service
   *       (if a Led installed it), so this is not needed; it is kept for
   *       compatibility. Likewise, do not call ledc_fade_func_uninstall()
   *       directly while any Led exists.
   */
  static void uninstall_isr();

  /**
   * @brief Can the LED settings can be changed for the channel? If this
   *        function returns true, then (threaded race conditions aside), the
   *        set_duty() and set_fade_with_time() functions should not block.
   * @param channel The channel to check
   * @return True if the channel settings can be changed, false otherwise
   */
  bool can_change(ledc_channel_t channel);

  /**
   * @brief Get the current duty cycle this channel has.
   * @details This is the duty cycle last set (by the config, set_duty(),
   *          set_pwm() or a finished fade), quantized to the duty resolution,
   *          even before the hardware applies it at the start of the next PWM
   *          period. While a fade is in progress it is instead the duty the
   *          fade has reached so far.
   * @param channel The channel in question
   * @return The duty percentage [0.0f, 100.0f] if the channel is managed,
   *         std::nullopt otherwise
   */
  std::optional<float> get_duty(ledc_channel_t channel) const;

  /**
   * @brief Set the duty cycle for this channel.
   * @note This function will block until until a current fade process
   *        completes (if there is one).
   * @param channel The channel to set the duty cycle for.
   * @param duty_percent The new duty percentage, [0.0, 100.0].
   * @return True if the duty cycle was set successfully, false otherwise.
   */
  bool set_duty(ledc_channel_t channel, float duty_percent);

  /**
   * @brief Get the frequency of the LEDC channel.
   * @param channel The channel in question
   * @return The frequency in Hz if the channel is managed, std::nullopt
   *         otherwise
   */
  std::optional<size_t> get_frequency(ledc_channel_t channel) const;

  /**
   * @brief Set the frequency of the LEDC channel.
   * @note This function will block until until a current fade process
   *        completes (if there is one).
   * @param channel The channel to set the frequency for.
   * @param frequency_hz The new frequency in Hz.
   * @return True if the frequency was set successfully, false otherwise.
   */
  bool set_frequency(ledc_channel_t channel, size_t frequency_hz);

  /**
   * @brief Set the PWM frequency and duty cycle for this channel.
   * @note This function will block until until a current fade process
   *        completes (if there is one).
   * @param channel The channel to set the frequency and duty cycle for.
   * @param frequency_hz The new frequency in Hz.
   * @param duty_percent The new duty percentage, [0.0, 100.0].
   * @return True if the frequency and duty cycle were set successfully, false otherwise.
   */
  bool set_pwm(ledc_channel_t channel, size_t frequency_hz, float duty_percent);

  /**
   * @brief Set the duty cycle for this channel, fading from the current duty
   *        cycle to the new duty cycle over \p fade_time_ms milliseconds.
   * @note This function will block until until a current fade process
   *        completes (if there is one).
   * @param channel The channel to fade.
   * @param duty_percent The new duty percentage to fade to, [0.0, 100.0].
   * @param fade_time_ms The number of milliseconds for which to fade.
   * @return True if the fade was set successfully, false otherwise.
   */
  bool set_fade_with_time(ledc_channel_t channel, float duty_percent, uint32_t fade_time_ms);

protected:
  static std::mutex fade_service_mutex;
  static bool fade_service_installed; ///< installed by a Led (which may uninstall it)
  static size_t num_leds;             ///< Led objects alive, guarded by fade_service_mutex

  /**
   * @brief Get the index of channel in channels_, -1 if not found.
   * @note We implement this instead of using std::find because we cannot use
   *       an iterator efficiently with the semaphore array which we need to
   *       do.
   * @param channel Channel to find.
   * @return -1 if not found, index of channel if found.
   */
  int get_channel_index(ledc_channel_t channel) const;

  /// Convert a duty percentage (clamped to [0, 100]) to the raw LEDC duty.
  uint32_t to_raw_duty(float duty_percent) const;
  /// Convert a raw LEDC duty to a duty percentage.
  float to_duty_percent(uint32_t raw_duty) const;

  /**
   * This callback function will be called when fade operation has ended
   * Use callback only if you are aware it is being called inside an ISR
   * Otherwise, you can use a semaphore to unblock tasks
   */
  static bool cb_ledc_fade_end_event(const ledc_cb_param_t *param, void *user_arg);

  ledc_timer_bit_t duty_resolution_;
  uint32_t max_raw_duty_;
  std::vector<SemaphoreHandle_t> fade_semaphores_;
  // whether each channel's fade-end callback was registered (the fade service
  // was installed), so that the destructor only unregisters those
  std::vector<bool> callbacks_registered_;
  std::vector<ChannelConfig> channels_;
  // the raw duty each channel was last set to (or is fading to): the LEDC
  // duty register only takes a new duty at the next PWM period, so reading it
  // back right after setting it returns the old duty
  std::vector<std::atomic<uint32_t>> target_duties_;
  // when each channel's last fade is expected to end (esp_timer time, us);
  // written by set_fade_with_time() while it holds the channel's semaphore
  std::vector<int64_t> fade_end_us_;
  // whether the constructor configured the timer (see is_valid())
  bool timer_configured_{false};
};
} // namespace espp

// for libfmt printing of ledc_channel_t
template <> struct fmt::formatter<ledc_channel_t> : fmt::formatter<std::string> {
  template <typename FormatContext> auto format(ledc_channel_t channel, FormatContext &ctx) const {
    return fmt::formatter<std::string>::format(
        "LEDC Channel " + std::to_string(static_cast<int>(channel)), ctx);
  }
};

template <> struct fmt::formatter<espp::Led::ChannelConfig> : fmt::formatter<std::string> {
  template <typename FormatContext>
  auto format(const espp::Led::ChannelConfig &config, FormatContext &ctx) const {
    return fmt::formatter<std::string>::format(
        "LEDC Channel Config: GPIO " + std::to_string(config.gpio) + ", Channel " +
            std::to_string(static_cast<int>(config.channel)) + ", Timer " +
            std::to_string(static_cast<int>(config.timer)) + ", Duty " +
            std::to_string(config.duty) + "%, Speed Mode " +
            std::to_string(static_cast<int>(config.speed_mode)),
        ctx);
  }
};
