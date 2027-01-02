#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>

#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#ifndef ESP_IDF_VERSION_VAL
#define ESP_IDF_VERSION_VAL(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#endif
#ifndef ESP_IDF_VERSION
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(0, 0, 0)
#endif
#include "soc/soc_caps.h"

#include "base_component.hpp"

namespace espp {
/**
 * @brief Interface for controlling the 6 PWMs (high/low sides for phases
 *        A,B,C) of a brushless dc motor (BLDC motor). Wraps around the ESP32
 *        https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/mcpwm.html
 *        peripheral.
 */
class BldcDriver : public BaseComponent {
public:
  static constexpr size_t TIMER_RESOLUTION_HZ = 80 * 1000 * 1000;
  static constexpr size_t FREQUENCY_HZ = 20 * 1000;
  static constexpr size_t TICKS_PER_PERIOD = (TIMER_RESOLUTION_HZ / FREQUENCY_HZ);

  /**
   *  @brief Configure the driver for 6-channel control of a BLDC.
   */
  struct Config {
    int gpio_a_h;               /**< Phase A high side gpio. */
    int gpio_a_l;               /**< Phase A low side gpio. */
    int gpio_b_h;               /**< Phase B high side gpio. */
    int gpio_b_l;               /**< Phase B low side gpio. */
    int gpio_c_h;               /**< Phase C high side gpio. */
    int gpio_c_l;               /**< Phase C low side gpio. */
    int gpio_enable{-1};        /**< Enable pin for the BLDC driver (if any). */
    int gpio_fault{-1};         /**< Fault pin for the BLDC driver (if any). */
    float power_supply_voltage; /**< Voltage of the power supply. */
    float limit_voltage{-1}; /**< What voltage the motor should be limited to. Less than 0 means no
                                limit. Will be clamped to power supply voltage. */
    uint64_t dead_zone_ns{
        100}; /**< Dead zone in nanoseconds. Will be applied to both sides of the waveform. */
    /**
     * @brief Interrupt priority for the MCPWM timer.
     *
     * 0 (the default) lets the driver allocate a low-priority interrupt and
     * preserves the previous behavior. Set to 1, 2, or 3 to request a specific
     * level. Only levels 1-3 may be used: levels 4-7 are high-priority interrupts
     * whose handlers must be written in assembly and cannot call C/C++ code (and
     * some are reserved by the system), so they cannot be used here. Values
     * outside the range [0, 3] are clamped (with a warning). Requires
     * ESP-IDF >= 5.1; ignored on older versions.
     *
     * @see
     * https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/hlinterrupts.html
     */
    int intr_priority{0};
    espp::Logger::Verbosity log_level{
        espp::Logger::Verbosity::WARN}; /**< Verbosity for the bldc driver. */
  };

  /**
   * @brief Initialize the bldc driver.
   * @note Enables the driver.
   * @param config Config used to initialize the driver.
   */
  explicit BldcDriver(const Config &config)
      : BaseComponent("BldcDriver", config.log_level)
      , gpio_ah_((gpio_num_t)config.gpio_a_h)
      , gpio_al_((gpio_num_t)config.gpio_a_l)
      , gpio_bh_((gpio_num_t)config.gpio_b_h)
      , gpio_bl_((gpio_num_t)config.gpio_b_l)
      , gpio_ch_((gpio_num_t)config.gpio_c_h)
      , gpio_cl_((gpio_num_t)config.gpio_c_l)
      , gpio_en_(config.gpio_enable)
      , gpio_fault_(config.gpio_fault)
      , dead_zone_ns_(config.dead_zone_ns) {
    configure_power(config.power_supply_voltage, config.limit_voltage);
    init(config);
  }

  /**
   * @brief Disable the BldcDriver and destroy it.
   */
  ~BldcDriver() {
    disable();
    const std::array<gpio_num_t, 6> pins{gpio_ah_, gpio_al_, gpio_bh_,
                                         gpio_bl_, gpio_ch_, gpio_cl_};
    for (size_t i = 0; i < generators_.size(); i++) {
      if (generators_[i])
        mcpwm_del_generator(generators_[i]);
      // Some versions of ESP-IDF before 5.4 leave the pin as an output of the MCPWM, and
      // others with a pull-up, which could switch the gate on. One pin after the other, so
      // that it is never both of a phase
      gpio_set_direction(pins[i], GPIO_MODE_INPUT);
      gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
    }
    for (auto &comp : comparators_) {
      if (comp)
        mcpwm_del_comparator(comp);
    }
    // (it only exists with a fault pin)
    if (fault_handle_)
      mcpwm_del_fault(fault_handle_);
    for (auto &fault : soft_faults_) {
      if (fault)
        mcpwm_del_fault(fault);
    }
    for (auto &oper : operators_) {
      if (oper)
        mcpwm_del_operator(oper);
    }
    if (timer_)
      mcpwm_del_timer(timer_);
    used_groups_ &= ~(1U << group_id_);
  }

  /**
   * @brief Enable the driver, set the enable pin high (if we were provided an
   *        enable pin), and let the gates be driven again, with the duty cycles
   *        that were set last.
   */
  void enable() {
    esp_err_t err = ESP_OK;
    {
      // (nothing is logged while this is held: another task may be waiting in disable())
      std::lock_guard<std::recursive_mutex> lock(enable_mutex_);
      if (enabled_) {
        return;
      }
      err = mcpwm_timer_enable(timer_);
      if (err == ESP_OK) {
        err = mcpwm_timer_start_stop(timer_, MCPWM_TIMER_START_NO_STOP);
      }
      if (err == ESP_OK) {
        // (the gates follow the PWM again from its first period on: see force_gates_low())
        enabled_ = true;
        if (gpio_en_ >= 0) {
          gpio_set_level((gpio_num_t)gpio_en_, 1);
        }
      }
    }
    if (err != ESP_OK) {
      logger_.error("Failed to start the timer: {}", esp_err_to_name(err));
    } else {
      logger_.info("Enabled");
    }
  }

  /**
   * @brief Disable the driver: set the enable pin low (if we were provided an
   *        enable pin), force all six gates low, and stop the PWM.
   * @details With the high side and the low side of each phase off, no current
   *          is driven through the motor and it coasts. It is not braked.
   * @note This blocks for a little more than one PWM period (about 85 us on an
   *       ESP32-S3, and up to 0.2 ms the first time), after which the gates are low.
   *       For that time no other task runs on this core. It also
   *       waits while another task is in enable(), disable() or
   *       register_pwm_sample_callback(). Not for interrupts.
   */
  void disable() {
    std::unique_lock<std::recursive_mutex> lock(enable_mutex_);
    if (!enabled_) {
      return;
    }
    if (gpio_en_ >= 0) {
      gpio_set_level((gpio_num_t)gpio_en_, 0);
    }
    // No other task may take the core before the gates are low for good: until then
    // they can be as they were at any moment of the period, such as one side fully on
    vTaskSuspendAll();
    // Stopping the timer is not enough: the gates would stay as they are at that
    // moment, and always with one side of each phase on
    force_gates_low();
    mcpwm_timer_start_stop(timer_, MCPWM_TIMER_STOP_FULL);
    // It stops within a period, in which a new one may begin. The gates would follow the
    // PWM again from there on, so they are forced low all the time
    static constexpr auto PERIOD = std::chrono::microseconds(1000000 / FREQUENCY_HZ);
    const auto end = std::chrono::steady_clock::now() + PERIOD + std::chrono::microseconds(10);
    while (std::chrono::steady_clock::now() < end) {
      force_gates_low();
    }
    const auto err = force_gates_low(); // and this stays
    xTaskResumeAll();
    mcpwm_timer_disable(timer_);
    enabled_ = false;
    lock.unlock();
    if (err != ESP_OK) {
      logger_.error("Failed to force the gates low: {}", esp_err_to_name(err));
    }
    logger_.info("Disabled");
  }

  /**
   * @brief Check if the driver is enabled.
   * @return True if the driver is enabled, false otherwise.
   */
  bool is_enabled() const { return enabled_; }

  /**
   * @brief Check if the driver is faulted.
   * @note If no fault pin was provided, this will always return false.
   * @return True if the driver is faulted, false otherwise.
   */
  bool is_faulted() {
    if (gpio_fault_ < 0) {
      return false;
    }
    return gpio_get_level((gpio_num_t)gpio_fault_) == 1;
  }

  /**
   * @brief Register a callback fired once per PWM period at the timer "full"
   *        (TEP) event, i.e. when the counter reaches its peak.
   * @param callback Function to call at each TEP event. Pass nullptr to clear a
   *        previously registered callback.
   * @return True if the callback was registered (or cleared) successfully.
   * @details For this driver's center-aligned (up/down) configuration the
   *          low-side FETs are conducting around the TEP event, which is the
   *          correct instant to sample low-side shunt currents for FOC current
   *          sensing. Wire this to start / read your current-sense ADC so the
   *          samples are synchronized to the PWM. The larger the duty cycle of a
   *          phase, the shorter its low side conducts, and with 1.0 it does not.
   * @note The callback runs in interrupt context. Keep it short (e.g. kick off
   *       an ADC conversion or read a pre-triggered result) and non-blocking. Do
   *       not use it with CONFIG_MCPWM_ISR_CACHE_SAFE (CONFIG_MCPWM_ISR_IRAM_SAFE
   *       in older versions of ESP-IDF): a std::function cannot be called while the flash is
   *       being written.
   * @note The callback is also called inside a spinlock critical section
   *       (interrupts masked on that core, and the other core spinning if it
   *       registers a callback at the same time), so it must stay short and
   *       must never block: no mutexes, queues, delays, logging or other
   *       FreeRTOS calls that can wait.
   * @note Registering the callback briefly disables and re-enables the MCPWM
   *       timer (the ESP-IDF API requires the timer to be in the init state to
   *       attach event callbacks), so register it during setup before the motor
   *       is spinning.
   * @note This waits while another task is in enable(), disable() or this function. Not
   *       for interrupts, and so not for the callback itself.
   */
  bool register_pwm_sample_callback(std::function<void()> callback) {
    // The TEP interrupt may be calling the current callback right now (on the
    // other core): swap under the same spinlock the ISR holds while it calls
    // it, and let the previous callback be destroyed (when `callback` goes out
    // of scope) only after the swap.
    portENTER_CRITICAL(&sample_callback_lock_);
    std::swap(pwm_sample_callback_, callback);
    portEXIT_CRITICAL(&sample_callback_lock_);
    // (another task that registers a callback, or disables the driver, waits until this is
    // done. So its disable() is not undone here)
    std::lock_guard<std::recursive_mutex> lock(enable_mutex_);
    // the trampoline only needs to be attached once; subsequent calls just swap
    // the stored std::function.
    if (sample_cbs_registered_) {
      return true;
    }
    // the ESP-IDF MCPWM API requires the timer to be in the init (disabled)
    // state to register event callbacks, so disable it if necessary and
    // re-enable afterwards.
    bool was_enabled = enabled_;
    if (was_enabled) {
      disable();
    }
    mcpwm_timer_event_callbacks_t cbs = {};
    cbs.on_full = &BldcDriver::on_timer_full;
    auto err = mcpwm_timer_register_event_callbacks(timer_, &cbs, this);
    if (err != ESP_OK) {
      logger_.error("Failed to register PWM sample callback: {}", esp_err_to_name(err));
      if (was_enabled) {
        enable();
      }
      return false;
    }
    sample_cbs_registered_ = true;
    if (was_enabled) {
      enable();
    }
    return true;
  }

  /**
   * @brief This function does nothing, merely exists for later if we choose
   *        to implement it as part of the FOC control algorithm.
   * @note The integers provided are -1 (low), 0 (high impedance), and 1
   *       (active) for the 3 possible states.
   * @param state_a Desired state for phase A.
   * @param state_b Desired state for phase B.
   * @param state_c Desired state for phase C.
   */
  void set_phase_state(int state_a, int state_b, int state_c) {
    // TODO: we don't do anything for this...
  }

  /**
   * @brief Set the phase voltages (in volts) to the driver.
   * @note Uses the previously configured power supply voltage and limit
   *       voltage (if any was provided) to convert to the appropriate pwm.
   * @param ua Desired voltage [0.0f, power_supply_voltage] for phase A.
   * @param ub Desired voltage [0.0f, power_supply_voltage] for phase B.
   * @param uc Desired voltage [0.0f, power_supply_voltage] for phase C.
   */
  void set_voltage(float ua, float ub, float uc) {
    if (!enabled_) {
      logger_.warn("Cannot set voltage, not enabled!");
      return;
    }
    float limit = limit_voltage_;
    ua = std::clamp(ua, 0.0f, limit);
    ub = std::clamp(ub, 0.0f, limit);
    uc = std::clamp(uc, 0.0f, limit);
    float full_power = power_supply_voltage_;
    float dc_a = std::clamp(ua / full_power, 0.0f, 1.0f);
    float dc_b = std::clamp(ub / full_power, 0.0f, 1.0f);
    float dc_c = std::clamp(uc / full_power, 0.0f, 1.0f);
    set_pwm(dc_a, dc_b, dc_c);
  }

  /**
   * @brief Directly set the duty cycle in range [0.0, 1.0] for each phase.
   * @param duty_a Duty cycle [0.0, 1.0] for phase A.
   * @param duty_b Duty cycle [0.0, 1.0] for phase B.
   * @param duty_c Duty cycle [0.0, 1.0] for phase C.
   */
  void set_pwm(float duty_a, float duty_b, float duty_c) {
    if (!enabled_) {
      logger_.warn("Cannot set pwm, not enabled!");
      return;
    }

    duty_a = std::clamp(duty_a, 0.0f, 1.0f);
    duty_b = std::clamp(duty_b, 0.0f, 1.0f);
    duty_c = std::clamp(duty_c, 0.0f, 1.0f);

    // NOTE: You'll get errors if you multiply by the configured
    // TICKS_PER_PERIOD, but no issues if you divide by 2 and it seems to work
    // :)
    uint32_t a_ticks = (uint32_t)(duty_a * (float)(TICKS_PER_PERIOD / 2));
    uint32_t b_ticks = (uint32_t)(duty_b * (float)(TICKS_PER_PERIOD / 2));
    uint32_t c_ticks = (uint32_t)(duty_c * (float)(TICKS_PER_PERIOD / 2));

    mcpwm_comparator_set_compare_value(comparators_[0], a_ticks);
    mcpwm_comparator_set_compare_value(comparators_[1], b_ticks);
    mcpwm_comparator_set_compare_value(comparators_[2], c_ticks);
  }

  /**
   * @brief Update the power supply configuration and optional motor voltage
   *        limit.
   * @param power_supply_voltage New max voltage (volts) from the power
   *        supply.
   * @param voltage_limit New limit voltage (volts) to allow to the motor.
   */
  void configure_power(float power_supply_voltage, float voltage_limit = -1.0f) {
    power_supply_voltage_ = power_supply_voltage;
    if (voltage_limit > 0) {
      limit_voltage_ = std::min(voltage_limit, power_supply_voltage_.load());
    } else {
      limit_voltage_ = power_supply_voltage_.load();
    }
  }

  /**
   * @brief Get the current motor voltage limit (if any).
   * @return Voltage limit the driver will allow to the motor.
   */
  float get_voltage_limit() const { return limit_voltage_.load(); }

  /**
   * @brief Get the configured power supply voltage.
   * @return Maximum voltage the driver can supply to the motor.
   */
  float get_power_supply_limit() const { return power_supply_voltage_.load(); }

  /**
   * @brief Set the power supply voltage.
   * @param voltage New power supply voltage.
   * @note Will update the voltage limit to the minimum of the current limit and
   *       the new power supply voltage.
   */
  void set_power_supply_voltage(float voltage) {
    power_supply_voltage_ = voltage;
    limit_voltage_ = std::min(limit_voltage_.load(), voltage);
  }

  /**
   * @brief Set the voltage limit.
   * @param voltage New voltage limit.
   * @note Will be clamped to the power supply voltage.
   */
  void set_voltage_limit(float voltage) {
    limit_voltage_ = std::min(voltage, power_supply_voltage_.load());
  }

protected:
  // The groups of the MCPWM peripheral that other objects of this class have: each one
  // needs all operators of a group
  static std::atomic<uint32_t> used_groups_;

  // ISR trampoline for the MCPWM timer "full" (TEP) event. Runs in interrupt
  // context and forwards to the user-registered PWM sample callback (if any).
  // (It is in the source file, as a function in IRAM cannot be inline.)
  static bool on_timer_full(mcpwm_timer_handle_t, const mcpwm_timer_event_data_t *, void *user_ctx);

  void init(const Config &config) {
    configure_enable_gpio();
    take_group(config.intr_priority);
    configure_fault();
    configure_comparators();
    configure_generators();
    configure_soft_faults();
    ESP_ERROR_CHECK(force_gates_low()); // until enable()
    enable();
  }

  // Take the first group of the MCPWM peripheral that has a timer and three operators
  // for this driver, and create them. It aborts if there is none.
  void take_group(int intr_priority) {
    esp_err_t err = ESP_OK;
    for (group_id_ = 0;; group_id_++) {
      const uint32_t bit = 1U << group_id_;
      if (used_groups_.fetch_or(bit) & bit) {
        continue; // another object of this class has it
      }
      err = configure_timer(intr_priority);
      if (err == ESP_OK) {
        err = configure_operators();
      }
      if (err == ESP_OK || err == ESP_ERR_INVALID_ARG) {
        break; // it has worked, or there is no such group
      }
      // other code uses a part of it
      logger_.info("MCPWM group {} is in use: {}", group_id_, esp_err_to_name(err));
      for (auto &oper : operators_) {
        if (oper) {
          mcpwm_del_operator(oper);
          oper = nullptr;
        }
      }
      if (timer_) {
        mcpwm_del_timer(timer_);
        timer_ = nullptr;
      }
      used_groups_ &= ~bit;
    }
    if (err != ESP_OK) {
      logger_.error("There is no MCPWM group that has a timer and three operators free");
    }
    ESP_ERROR_CHECK(err);
  }

  void configure_enable_gpio() {
    if (gpio_en_ < 0) {
      return;
    }
    logger_.info("Configure enable pin");
    gpio_config_t drv_en_config;
    memset(&drv_en_config, 0, sizeof(drv_en_config));
    drv_en_config.pin_bit_mask = 1ULL << gpio_en_;
    drv_en_config.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&drv_en_config));
    gpio_set_level((gpio_num_t)gpio_en_, 0);
  }

  esp_err_t configure_timer(int intr_priority) {
    logger_.info("Create MCPWM timer, group: {}", group_id_);
    mcpwm_timer_config_t timer_config;
    memset(&timer_config, 0, sizeof(timer_config));
    timer_config.group_id = group_id_;
    timer_config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    timer_config.resolution_hz = TIMER_RESOLUTION_HZ;
    timer_config.count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN;
    timer_config.period_ticks = TICKS_PER_PERIOD;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    // mcpwm_timer_config_t::intr_priority was added in ESP-IDF v5.1. Leaving it at 0
    // preserves the previous behavior (driver picks a low priority), so this remains
    // backwards-compatible for callers that do not set Config::intr_priority. Only
    // interrupt levels 1-3 are usable; 4-7 are high-priority (assembly-only, some
    // reserved) interrupts, so clamp out-of-range values here instead of letting
    // mcpwm_new_timer() fail and ESP_ERROR_CHECK abort.
    if (intr_priority < 0 || intr_priority > 3) {
      logger_.warn("intr_priority {} out of range [0, 3]; clamping", intr_priority);
      intr_priority = std::clamp(intr_priority, 0, 3);
    }
    timer_config.intr_priority = intr_priority;
#else
    (void)intr_priority; // interrupt priority is not configurable before IDF v5.1
#endif
    return mcpwm_new_timer(&timer_config, &timer_);
  }

  esp_err_t configure_operators() {
    logger_.info("Create MCPWM operator, group: {}", group_id_);
    mcpwm_operator_config_t operator_config;
    memset(&operator_config, 0, sizeof(operator_config));
    operator_config.group_id = group_id_;
    for (int i = 0; i < 3; i++) {
      auto err = mcpwm_new_operator(&operator_config, &operators_[i]);
      if (err != ESP_OK) {
        return err;
      }
    }

    logger_.info("Connect operators to the same timer");
    for (int i = 0; i < 3; i++) {
      auto err = mcpwm_operator_connect_timer(operators_[i], timer_);
      if (err != ESP_OK) {
        return err;
      }
    }
    return ESP_OK;
  }

  void configure_fault() {
    if (gpio_fault_ < 0) {
      return;
    }
    logger_.info("Create fault detector, group: {}", group_id_);
    mcpwm_gpio_fault_config_t gpio_fault_config{};
    memset(&gpio_fault_config, 0, sizeof(gpio_fault_config));
    gpio_fault_config.gpio_num = (gpio_num_t)gpio_fault_;
    gpio_fault_config.group_id = group_id_;
    gpio_fault_config.flags.active_level = 1; // high level means fault, refer to TMC6300 datasheet
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
    gpio_fault_config.flags.pull_down = true;    // internally pull down
    gpio_fault_config.flags.io_loop_back = true; // enable loop back to GPIO input
#endif
    ESP_ERROR_CHECK(mcpwm_new_gpio_fault(&gpio_fault_config, &fault_handle_));

    logger_.info("Set brake mode on the fault event");
    mcpwm_brake_config_t brake_config{};
    memset(&brake_config, 0, sizeof(brake_config));
    brake_config.brake_mode = MCPWM_OPER_BRAKE_MODE_CBC;
    brake_config.fault = fault_handle_;
    brake_config.flags.cbc_recover_on_tez = true;
    for (int i = 0; i < 3; i++) {
      ESP_ERROR_CHECK(mcpwm_operator_set_brake_on_fault(operators_[i], &brake_config));
    }

    logger_.info("Configure fault pin");
    gpio_config_t drv_fault_config;
    memset(&drv_fault_config, 0, sizeof(drv_fault_config));
    drv_fault_config.pin_bit_mask = 1ULL << gpio_fault_;
    drv_fault_config.mode = GPIO_MODE_INPUT;
    drv_fault_config.pull_up_en = GPIO_PULLUP_DISABLE;
    drv_fault_config.pull_down_en = GPIO_PULLDOWN_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&drv_fault_config));
  }

  // The faults with which force_gates_low() works, one for each phase.
  //
  // They last until the next period (cycle by cycle, CBC), as the one of the fault pin,
  // and are not one-shot faults (OST). ESP-IDF leaves a bit set after it has cleared a
  // one-shot fault, and then the chip ignores the CBC faults of the same operator.
  void configure_soft_faults() {
    for (size_t i = 0; i < operators_.size(); i++) {
      mcpwm_soft_fault_config_t fault_config;
      memset(&fault_config, 0, sizeof(fault_config));
      ESP_ERROR_CHECK(mcpwm_new_soft_fault(&fault_config, &soft_faults_[i]));

      mcpwm_brake_config_t brake_config;
      memset(&brake_config, 0, sizeof(brake_config));
      brake_config.brake_mode = MCPWM_OPER_BRAKE_MODE_CBC;
      brake_config.fault = soft_faults_[i];
      brake_config.flags.cbc_recover_on_tez = true;
      ESP_ERROR_CHECK(mcpwm_operator_set_brake_on_fault(operators_[i], &brake_config));
    }
  }

  // Force both gates of each phase low, behind the dead time stage which makes the low
  // side the opposite of the high side. This lasts until the timer begins a new period:
  // for good if it does not run.
  // (This does not log, as no other task can run while disable() calls it.)
  esp_err_t force_gates_low() {
    esp_err_t result = ESP_OK;
    for (auto &fault : soft_faults_) {
      auto err = mcpwm_soft_fault_activate(fault);
      if (err != ESP_OK) {
        result = err;
      }
    }
    return result;
  }

  void configure_comparators() {
    logger_.info("Create comparators");
    mcpwm_comparator_config_t compare_config;
    memset(&compare_config, 0, sizeof(compare_config));
    compare_config.flags.update_cmp_on_tez = true;
    for (int i = 0; i < 3; i++) {
      ESP_ERROR_CHECK(mcpwm_new_comparator(operators_[i], &compare_config, &comparators_[i]));
      // set compare value to 0, we will adjust the speed in a period timer callback
      ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparators_[i], 0));
    }
  }

  void configure_generators() {
    logger_.info("Create generators");
    mcpwm_generator_config_t gen_config = {};
    const gpio_num_t gen_gpios[6] = {gpio_ah_, gpio_al_, gpio_bh_, gpio_bl_, gpio_ch_, gpio_cl_};
    for (int i = 0; i < 6; i++) {
      gen_config.gen_gpio_num = gen_gpios[i];
      ESP_ERROR_CHECK(mcpwm_new_generator(operators_[i / 2], &gen_config, &generators_[i]));
    }

    // set high and low generators to output the same waveform using the
    // comparator. we will use the dead time module to add edge delay, also make
    // gen_high and gen_low complementary

    // A high / low
    configure_generator_action(generators_[0], generators_[1], comparators_[0]);
    configure_generator_deadtime(generators_[0], generators_[1]);
    // B high / low
    configure_generator_action(generators_[2], generators_[3], comparators_[1]);
    configure_generator_deadtime(generators_[2], generators_[3]);
    // C high / low
    configure_generator_action(generators_[4], generators_[5], comparators_[2]);
    configure_generator_deadtime(generators_[4], generators_[5]);
  }

  void configure_generator_action(mcpwm_gen_handle_t &gen_high, mcpwm_gen_handle_t &gen_low,
                                  mcpwm_cmpr_handle_t comp) {
    logger_.info("Setup generator action");

    // set high/low generators to output low when the timer is counting up, and
    // high when the timer is counting down.
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        gen_high,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comp, MCPWM_GEN_ACTION_LOW)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        gen_high,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comp, MCPWM_GEN_ACTION_HIGH)));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        gen_low,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comp, MCPWM_GEN_ACTION_LOW)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        gen_low,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comp, MCPWM_GEN_ACTION_HIGH)));

    // set the brake event to stop the motor (set low) for both the high and low generators,
    // whether the timer is counting up or down then
    for (auto gen : {gen_high, gen_low}) {
      for (auto direction : {MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_DIRECTION_DOWN}) {
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_brake_event(
            gen, MCPWM_GEN_BRAKE_EVENT_ACTION(direction, MCPWM_OPER_BRAKE_MODE_CBC,
                                              MCPWM_GEN_ACTION_LOW)));
      }
    }
  }

  void configure_generator_deadtime(mcpwm_gen_handle_t &gen_high, mcpwm_gen_handle_t &gen_low) {
    logger_.info("Setup generator deadtime");
    // TODO: determine the right number of ticks here....
    mcpwm_dead_time_config_t dt_config;

    uint32_t dead_zone_ticks = (uint32_t)((dead_zone_ns_ * TIMER_RESOLUTION_HZ) / 1000000000UL);

    memset(&dt_config, 0, sizeof(dt_config));
    dt_config.posedge_delay_ticks = dead_zone_ticks;
    ESP_ERROR_CHECK(mcpwm_generator_set_dead_time(gen_high, gen_high, &dt_config));

    memset(&dt_config, 0, sizeof(dt_config));
    dt_config.negedge_delay_ticks = dead_zone_ticks;
    dt_config.flags.invert_output = true;
    ESP_ERROR_CHECK(mcpwm_generator_set_dead_time(gen_high, gen_low, &dt_config));
  }

  gpio_num_t gpio_ah_;
  gpio_num_t gpio_al_;
  gpio_num_t gpio_bh_;
  gpio_num_t gpio_bl_;
  gpio_num_t gpio_ch_;
  gpio_num_t gpio_cl_;
  int gpio_en_;
  int gpio_fault_;
  mcpwm_fault_handle_t fault_handle_{nullptr};
  std::atomic<float> power_supply_voltage_;
  std::atomic<float> limit_voltage_;
  uint64_t dead_zone_ns_;
  int group_id_{0};
  // held while the driver is enabled or disabled, or a callback is registered
  std::recursive_mutex enable_mutex_;
  std::atomic<bool> enabled_{false};
  mcpwm_timer_handle_t timer_{nullptr};
  std::array<mcpwm_oper_handle_t, 3> operators_{};
  std::array<mcpwm_cmpr_handle_t, 3> comparators_{};
  std::array<mcpwm_gen_handle_t, 6> generators_{};
  std::array<mcpwm_fault_handle_t, 3> soft_faults_{};

  // PWM-synchronized current-sampling support
  std::function<void()> pwm_sample_callback_{nullptr};
  // held by the TEP ISR while it calls pwm_sample_callback_, and by
  // register_pwm_sample_callback() while it swaps it
  portMUX_TYPE sample_callback_lock_ = portMUX_INITIALIZER_UNLOCKED;
  bool sample_cbs_registered_{false};
};
} // namespace espp
