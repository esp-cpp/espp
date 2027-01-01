#pragma once

#include <chrono>
#include <functional>
#include <string>

#include "base_component.hpp"
#include "task.hpp"

namespace espp {
/// @brief A timer that can be used to schedule tasks to run at a later time.
/// @details A timer can be used to schedule a task to run at a later time.
///          The timer will run in the background and will call the task when
///          the time is up. The timer can be canceled at any time. A timer
///          can be configured to run once or to repeat.
///
///          The timer uses a task to run in the background. The task will
///          sleep until the timer is ready to run. When the timer is ready to
///          run, the task will call the callback function. The callback
///          function can return true to cancel the timer or false to keep the
///          timer running. If the timer is configured to repeat, then the
///          callback function will be called again after the period has
///          elapsed. If the timer is configured to run once, then the
///          callback function will only be called once.
///
///          The timer can be configured to start automatically when it is
///          constructed. If the timer is not configured to start
///          automatically, then the timer can be started by calling start().
///          The timer can be canceled at any time by calling cancel().
///
/// @note The timer uses a task to run in the background, so the timer
///       callback function will be called in the context of the task. The
///       timer callback function should not block for a long time because it
///       will block the task. If the timer callback function blocks for a
///       long time, then the timer will not be able to keep up with the
///       period.
///
/// @note Timing resolution. On ESP / FreeRTOS the timer waits on the
///       scheduler, which can only resolve time to a single tick
///       (1 / CONFIG_FREERTOS_HZ seconds; e.g. 10 ms at the 100 Hz default,
///       1 ms at 1000 Hz). A period or delay that is shorter than - or within
///       a couple of ticks of - the tick period cannot be honored accurately:
///       it will be rounded up to a whole number of ticks and can jitter by up
///       to a full tick. The constructor, set_period() and start(delay) log a
///       warning when the requested period/delay is at or near the tick
///       period. For sub-tick or highly accurate periodic work, either raise
///       CONFIG_FREERTOS_HZ or use the esp_timer-based HighResolutionTimer
///       instead. The timer schedules against an absolute wake-up time (the
///       k-th callback targets start + k*period), so it does not accumulate
///       drift even when individual iterations jitter.
///
/// \section timer_ex1 Timer Example 1
/// \snippet timer_example.cpp timer example
/// \section timer_ex2 Timer Watchdog Example
/// \snippet timer_example.cpp timer watchdog example
/// \section timer_ex3 Timer Delay Example
/// \snippet timer_example.cpp timer delay example
/// \section timer_ex4 Oneshot Timer Example
/// \snippet timer_example.cpp timer oneshot example
/// \section timer_ex5 Timer Cancel Itself Example
/// \snippet timer_example.cpp timer cancel itself example
/// \section timer_ex6 Oneshot Timer Cancel Itself Then Start again with Delay Example
/// \snippet timer_example.cpp timer oneshot restart example
/// \section timer_ex7 Timer Update Period Example
/// \snippet timer_example.cpp timer update period example
/// \section timer_ex8 Timer AdvancedConfig Example
/// \snippet timer_example.cpp timer advanced config example
class Timer : public BaseComponent {
public:
  typedef std::function<bool()>
      callback_fn; ///< The callback function type. Return true to cancel the timer.

  /// @brief The configuration for the timer.
  struct Config {
    std::string_view name; ///< The name of the timer.
    std::chrono::duration<float>
        period; ///< The period of the timer. If 0, the timer callback will only be called once.
    std::chrono::duration<float> delay = std::chrono::duration<float>(
        0); ///< The delay before the first execution of the timer callback after start() is called.
    espp::Timer::callback_fn callback; ///< The callback function to call when the timer expires.
    bool auto_start{true}; ///< If true, the timer will start automatically when constructed.
    size_t stack_size_bytes{4096}; ///< The stack size of the task that runs the timer.
    size_t priority{0}; ///< Priority of the timer, see Task::BaseConfig::priority for what 0 is.
    int core_id{-1};    ///< Core ID of the timer, -1 means it is not pinned to any core.
    espp::Logger::Verbosity log_level =
        espp::Logger::Verbosity::WARN; ///< The log level for the timer.
  };

  /// @brief Advanced configuration for the timer.
  struct AdvancedConfig {
    std::chrono::duration<float>
        period; ///< The period of the timer. If 0, the timer callback will only be called once.
    std::chrono::duration<float> delay = std::chrono::duration<float>(
        0); ///< The delay before the first execution of the timer callback after start() is called.
    espp::Timer::callback_fn callback; ///< The callback function to call when the timer expires.
    bool auto_start{true}; ///< If true, the timer will start automatically when constructed.
    espp::Task::BaseConfig task_config; ///< The task configuration for the timer.
    espp::Logger::Verbosity log_level =
        espp::Logger::Verbosity::WARN; ///< The log level for the timer.
  };

  /// @brief Construct a new Timer object
  /// @param config The configuration for the timer.
  explicit Timer(const Config &config);

  /// @brief Construct a new Timer object
  /// @param config The configuration for the timer.
  explicit Timer(const AdvancedConfig &config);

  /// @brief Destroy the Timer object
  /// @details Cancels the timer if it is running.
  ~Timer();

  /// @brief Start the timer.
  /// @details Starts the timer. Does nothing if the timer is already running.
  /// @return true if the timer was started or is already running, false if the
  ///         timer could not be started.
  bool start();

  /// @brief Start the timer with a delay.
  /// @details Starts the timer with a delay. If the timer is already running,
  ///          this will cancel the timer and start it again with the new
  ///          delay. If the timer is not running, this will start the timer
  ///          with the delay. Overwrites any previous delay that might have
  ///          been set.
  /// @param delay The delay before the first execution of the timer callback.
  /// @return true if the timer was started or restarted, false if the timer
  ///         could not be started.
  bool start(const std::chrono::duration<float> &delay);

  /// @brief Stop the timer, same as cancel().
  /// @details Stops the timer, same as cancel().
  void stop();

  /// @brief Cancel the timer.
  /// @details Cancels the timer.
  void cancel();

#if defined(ESP_PLATFORM) || defined(_DOXYGEN_)
  /// @brief Start the task watchdog for the timer.
  /// @return true if the watchdog was started, false otherwise.
  /// @note This function is only available on ESP
  /// @note This function will do nothing unless CONFIG_ESP_TASK_WDT_EN is
  ///       enabled in the menuconfig. Default is y (enabled).
  /// @see stop_watchdog()
  /// @see Task::start_watchdog()
  /// @see Task::stop_watchdog()
  bool start_watchdog();

  /// @brief Stop the task watchdog for the timer.
  /// @return true if the watchdog was stopped, false otherwise.
  /// @note This function is only available on ESP
  /// @note This function will do nothing unless CONFIG_ESP_TASK_WDT_EN is
  ///       enabled in the menuconfig. Default is y (enabled).
  /// @see start_watchdog()
  /// @see Task::start_watchdog()
  /// @see Task::stop_watchdog()
  bool stop_watchdog();
#endif // ESP_PLATFORM || _DOXYGEN_

  /// @brief Set the period of the timer.
  /// @details Sets the period of the timer.
  /// @param period The period of the timer.
  /// @note If the period is 0, the timer will run once.
  /// @note If the period is negative, the period will not be set / updated.
  /// @note If the timer is running, the period will be updated after the
  ///       current period has elapsed.
  void set_period(const std::chrono::duration<float> &period);

  /// @brief Check if the timer is running.
  /// @details Checks if the timer is running.
  /// @return true if the timer is running, false otherwise.
  bool is_running() const;

protected:
  bool timer_callback_fn(std::mutex &m, std::condition_variable &cv, bool &task_notified);

  /// @brief Warn if a period/delay is at or near the FreeRTOS tick period.
  /// @details On ESP / FreeRTOS the scheduler can only resolve timing to a
  ///          single tick (1 / CONFIG_FREERTOS_HZ), so a period or delay that
  ///          is shorter than - or similar to - the tick period cannot be
  ///          honored accurately. This logs a warning in that case.
  /// @param duration The period or delay to check.
  /// @param what A short label ("period" or "delay") used in the warning.
  /// @note Does nothing off ESP_PLATFORM or when the duration is <= 0.
  void warn_if_below_tick_period(const std::chrono::microseconds &duration, const char *what) const;

  std::recursive_mutex mutex_;          ///< Mutex to protect the timer state.
  std::chrono::microseconds period_{0}; ///< The period of the timer. If 0, the timer will run once.
  std::chrono::microseconds delay_{0};  ///< The delay before the timer starts.
  std::atomic<bool> running_{false};    ///< True if the timer is running, false otherwise.
  std::chrono::time_point<std::chrono::steady_clock>
      start_time_; ///< The time point when the timer was started.
  std::chrono::time_point<std::chrono::steady_clock>
      delay_wakeup_time_; ///< The time point when the timer will wake up after the delay if any.
  std::chrono::time_point<std::chrono::steady_clock>
      wakeup_time_; ///< The time point when the timer will wake up.
  float period_float;
  float delay_float;
  callback_fn callback_;             ///< The callback function to call when the timer expires.
  std::unique_ptr<espp::Task> task_; ///< The task that runs the timer.
};
} // namespace espp
