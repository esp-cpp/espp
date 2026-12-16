#include "led.hpp"

#ifndef ESP_IDF_VERSION_VAL
#define ESP_IDF_VERSION_VAL(major, minor, patch) (((major) << 16) | ((minor) << 8) | (patch))
#endif
#ifndef ESP_IDF_VERSION
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(0, 0, 0)
#endif

#include <driver/gpio.h> // gpio_set_pull_mode, gpio_reset_pin
#include <esp_timer.h>

using namespace espp;

std::mutex Led::fade_service_mutex;
bool Led::fade_service_installed = false;
size_t Led::num_leds = 0;

bool IRAM_ATTR Led::cb_ledc_fade_end_event(const ledc_cb_param_t *param, void *user_arg) {
  portBASE_TYPE taskAwoken = pdFALSE;

  if (param->event == LEDC_FADE_END_EVT) {
    SemaphoreHandle_t sem = (SemaphoreHandle_t)user_arg;
    xSemaphoreGiveFromISR(sem, &taskAwoken);
  }

  return (taskAwoken == pdTRUE);
}

Led::Led(const Config &config) noexcept
    : BaseComponent("Led", config.log_level)
    , duty_resolution_(config.duty_resolution)
    , max_raw_duty_((uint32_t)(std::powf(2, (int)duty_resolution_) - 1))
    , channels_(config.channels)
    , target_duties_(config.channels.size())
    , fade_end_us_(config.channels.size(), 0) {

  logger_.info("Initializing timer");
  ledc_timer_config_t ledc_timer;
  memset(&ledc_timer, 0, sizeof(ledc_timer));
  ledc_timer.duty_resolution = duty_resolution_;
  ledc_timer.freq_hz = config.frequency_hz;
  ledc_timer.speed_mode = config.speed_mode;
  ledc_timer.timer_num = config.timer;
  ledc_timer.clk_cfg = config.clock_config;
  esp_err_t timer_err = ledc_timer_config(&ledc_timer);
  timer_configured_ = timer_err == ESP_OK;
  if (!timer_configured_) {
    // the channels are still set up (so the destructor's release of their
    // pins is the same either way), but nothing can change them: a fade on an
    // unconfigured timer would never end
    logger_.error("Failed to configure LEDC timer {} ({} Hz, {}-bit): {}. On chips whose "
                  "LEDC timers share one clock source, give every Led the same clock_config.",
                  (int)config.timer, config.frequency_hz, (int)duty_resolution_,
                  esp_err_to_name(timer_err));
  }

  logger_.info("Initializing channels");
  for (int i = 0; i < channels_.size(); i++) {
    const auto &conf = channels_[i];
    uint32_t actual_duty = to_raw_duty(conf.duty);
    target_duties_[i] = actual_duty;
    ledc_channel_config_t channel_conf;
    memset(&channel_conf, 0, sizeof(channel_conf));
    channel_conf.channel = conf.channel;
    channel_conf.duty = actual_duty;
    channel_conf.gpio_num = conf.gpio;
    channel_conf.speed_mode = conf.speed_mode;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
    channel_conf.sleep_mode = conf.sleep_mode;
#endif
    channel_conf.hpoint = 0;
    channel_conf.timer_sel = conf.timer;
    channel_conf.flags.output_invert = conf.output_invert;
    ledc_channel_config(&channel_conf);
  }

  logger_.info("Initializing the fade service");
  {
    std::lock_guard<std::mutex> lock(fade_service_mutex);
    num_leds++;
    if (!fade_service_installed) {
      auto install_fn = []() -> esp_err_t { return ledc_fade_func_install(0); };
      auto err = espp::task::run_on_core(install_fn, config.isr_core_id);
      if (err == ESP_ERR_INVALID_STATE) {
        // installed by other code: use it, but leave uninstalling it to them
        logger_.debug("ledc fade service already installed");
      } else if (err != ESP_OK) {
        logger_.error("install ledc fade service failed {}", esp_err_to_name(err));
      }
      fade_service_installed = err == ESP_OK;
    }
  }

  ledc_cbs_t callbacks = {.fade_cb = &Led::cb_ledc_fade_end_event};

  // we associate each channel with its own semaphore so that they can be
  // faded / controlled independently.
  logger_.info("Creating semaphores");
  fade_semaphores_.resize(channels_.size());
  for (auto &sem : fade_semaphores_) {
    sem = xSemaphoreCreateBinary();
    // go ahead and give to the semaphores so the functions will work
    xSemaphoreGive(sem);
  }
  callbacks_registered_.resize(channels_.size(), false);
  for (int i = 0; i < channels_.size(); i++) {
    auto err = ledc_cb_register(channels_[i].speed_mode, channels_[i].channel, &callbacks,
                                (void *)fade_semaphores_[i]);
    callbacks_registered_[i] = err == ESP_OK;
  }
}

Led::~Led() {
  // take each semaphore, so a fade in progress (whose end interrupt gives it)
  // has finished and no one is blocked on it. Bounded: a fade that has not
  // ended a second after it should have (its timer paused or stopped by other
  // code) would otherwise block forever, so stop it instead.
  for (int i = 0; i < fade_semaphores_.size(); i++) {
    const int64_t wait_us =
        std::max<int64_t>(fade_end_us_[i] - esp_timer_get_time(), 0) + 1'000'000;
    if (xSemaphoreTake(fade_semaphores_[i], pdMS_TO_TICKS(wait_us / 1000) + 1) == pdTRUE) {
      continue;
    }
    logger_.error("Fade on channel {} did not end; stopping it", channels_[i].channel);
#if SOC_LEDC_SUPPORT_FADE_STOP
    ledc_fade_stop(channels_[i].speed_mode, channels_[i].channel);
#endif
  }
  // unregister the fade-end callbacks before deleting the semaphores they
  // were given: a later fade on the channel must not give a deleted semaphore.
  // Only the channels whose callback was registered (the fade service was
  // installed), so that a Led without the fade service does not log an error
  // per channel.
  ledc_cbs_t no_callbacks = {.fade_cb = nullptr};
  for (int i = 0; i < channels_.size() && i < callbacks_registered_.size(); i++) {
    if (callbacks_registered_[i]) {
      ledc_cb_register(channels_[i].speed_mode, channels_[i].channel, &no_callbacks, nullptr);
    }
  }
  for (auto &sem : fade_semaphores_) {
    vSemaphoreDelete(sem);
  }

  // stop each channel's PWM and release its pin. The idle level is the LEDC
  // output signal's level, before the GPIO matrix applies the channel's
  // output_invert, so 0 is the off level (the level of duty 0) either way.
  for (const auto &conf : channels_) {
    auto gpio = static_cast<gpio_num_t>(conf.gpio);
    ledc_stop(conf.speed_mode, conf.channel, 0);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    // disables the pin's output and returns the pin's reservation, and frees
    // the channel in the driver. The pin's pulls are left as they were.
    ledc_channel_config_t deconfig;
    memset(&deconfig, 0, sizeof(deconfig));
    deconfig.speed_mode = conf.speed_mode;
    deconfig.channel = conf.channel;
    deconfig.deconfigure = true;
    ledc_channel_config(&deconfig);
#else
    // disables the pin's output and returns the pin's reservation, but also
    // enables the pin's internal pull-up, which (until the pull is set below)
    // pulls a non-inverted channel's pin to its on level
    gpio_reset_pin(gpio);
#endif
    // with its output disabled the pin is no longer driven: hold it at the off
    // level with its internal pull, so that the input of an LED driver, a
    // backlight enable or a MOSFET gate on it is not left floating (or, on
    // ESP-IDF < 6.0, pulled on). The pulls are pad settings, which work on a
    // pin that is no longer reserved.
    gpio_set_pull_mode(gpio, conf.output_invert ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
  }

  // the last Led uninstalls the fade service, if a Led installed it
  std::lock_guard<std::mutex> lock(fade_service_mutex);
  num_leds--;
  if (num_leds == 0 && fade_service_installed) {
    ledc_fade_func_uninstall();
    fade_service_installed = false;
  }
}

void Led::uninstall_isr() {
  std::lock_guard<std::mutex> lock(fade_service_mutex);
  // uninstalling the service frees every channel's fade record and with it
  // the fade-end callback a Led registered: a live Led's next fade would then
  // never give its semaphore back, and its next call would block forever
  if (num_leds == 0 && fade_service_installed) {
    ledc_fade_func_uninstall();
    fade_service_installed = false;
  }
}

bool Led::can_change(ledc_channel_t channel) {
  int index = get_channel_index(channel);
  if (index == -1) {
    return false;
  }
  auto &sem = fade_semaphores_[index];
  return uxSemaphoreGetCount(sem) == 1;
}

std::optional<float> Led::get_duty(ledc_channel_t channel) const {
  int index = get_channel_index(channel);
  if (index == -1) {
    return {};
  }
  // while a fade is in progress (its end interrupt has not yet given the
  // semaphore back), report how far it has got; otherwise the duty last set,
  // which the hardware only applies at the start of the next PWM period
  if (uxSemaphoreGetCount(fade_semaphores_[index]) == 0) {
    const auto &conf = channels_[index];
    return to_duty_percent(ledc_get_duty(conf.speed_mode, conf.channel));
  }
  return to_duty_percent(target_duties_[index]);
}

bool Led::set_duty(ledc_channel_t channel, float duty_percent) {
  int index = get_channel_index(channel);
  if (index == -1 || !timer_configured_) {
    return false;
  }
  auto conf = channels_[index];
  auto &sem = fade_semaphores_[index];
  // ensure that it's not fading if it is
  xSemaphoreTake(sem, portMAX_DELAY);
  uint32_t actual_duty = to_raw_duty(duty_percent);
  esp_err_t err = ledc_set_duty(conf.speed_mode, conf.channel, actual_duty);
  if (err != ESP_OK) {
    logger_.error("Failed to set duty for channel {}: {}", conf.channel, esp_err_to_name(err));
    xSemaphoreGive(sem);
    return false;
  }
  err = ledc_update_duty(conf.speed_mode, conf.channel);
  if (err == ESP_OK) {
    target_duties_[index] = actual_duty;
  }
  // make sure others can set this channel now as well
  xSemaphoreGive(sem);
  if (err != ESP_OK) {
    logger_.error("Failed to update duty for channel {}: {}", conf.channel, esp_err_to_name(err));
    return false;
  }
  return true;
}

std::optional<size_t> Led::get_frequency(ledc_channel_t channel) const {
  int index = get_channel_index(channel);
  if (index == -1) {
    return {};
  }
  const auto &conf = channels_[index];
  return ledc_get_freq(conf.speed_mode, conf.timer);
}

bool Led::set_frequency(ledc_channel_t channel, size_t frequency_hz) {
  int index = get_channel_index(channel);
  if (index == -1 || !timer_configured_) {
    return false;
  }
  auto conf = channels_[index];
  auto &sem = fade_semaphores_[index];
  // ensure that it's not fading if it is
  xSemaphoreTake(sem, portMAX_DELAY);
  auto err = ledc_set_freq(conf.speed_mode, conf.timer, frequency_hz);
  // make sure others can set this channel now as well
  xSemaphoreGive(sem);
  if (err != ESP_OK) {
    logger_.error("Failed to set frequency for channel {}: {}", conf.channel, esp_err_to_name(err));
    return false;
  }
  return true;
}

bool Led::set_pwm(ledc_channel_t channel, size_t frequency_hz, float duty_percent) {
  int index = get_channel_index(channel);
  if (index == -1 || !timer_configured_) {
    return false;
  }
  auto conf = channels_[index];
  auto &sem = fade_semaphores_[index];
  // ensure that it's not fading if it is
  xSemaphoreTake(sem, portMAX_DELAY);
  auto err = ledc_set_freq(conf.speed_mode, conf.timer, frequency_hz);
  if (err != ESP_OK) {
    logger_.error("Failed to set frequency for channel {}: {}", conf.channel, esp_err_to_name(err));
    xSemaphoreGive(sem);
    return false;
  }
  uint32_t actual_duty = to_raw_duty(duty_percent);
  err = ledc_set_duty(conf.speed_mode, conf.channel, actual_duty);
  if (err != ESP_OK) {
    logger_.error("Failed to set duty for channel {}: {}", conf.channel, esp_err_to_name(err));
    xSemaphoreGive(sem);
    return false;
  }
  err = ledc_update_duty(conf.speed_mode, conf.channel);
  if (err == ESP_OK) {
    target_duties_[index] = actual_duty;
  }
  // make sure others can set this channel now as well
  xSemaphoreGive(sem);
  if (err != ESP_OK) {
    logger_.error("Failed to update duty for channel {}: {}", conf.channel, esp_err_to_name(err));
    return false;
  }
  return true;
}

bool Led::set_fade_with_time(ledc_channel_t channel, float duty_percent, uint32_t fade_time_ms) {
  int index = get_channel_index(channel);
  if (index == -1 || !timer_configured_) {
    return false;
  }
  auto conf = channels_[index];
  auto &sem = fade_semaphores_[index];
  // ensure that it's not fading if it is
  xSemaphoreTake(sem, portMAX_DELAY);
  uint32_t actual_duty = to_raw_duty(duty_percent);
  esp_err_t err = ledc_set_fade_with_time(conf.speed_mode, conf.channel, actual_duty, fade_time_ms);
  if (err != ESP_OK) {
    logger_.error("Failed to set fade for channel {}: {}", conf.channel, esp_err_to_name(err));
    xSemaphoreGive(sem);
    return false;
  }
  // where the fade ends (get_duty reports the hardware's duty until it does).
  // Stored before the fade starts, since a short fade may end at once.
  uint32_t previous_duty = target_duties_[index].exchange(actual_duty);
  fade_end_us_[index] = esp_timer_get_time() + static_cast<int64_t>(fade_time_ms) * 1000;
  err = ledc_fade_start(conf.speed_mode, conf.channel, LEDC_FADE_NO_WAIT);
  if (err != ESP_OK) {
    logger_.error("Failed to start fade for channel {}: {}", conf.channel, esp_err_to_name(err));
    target_duties_[index] = previous_duty;
    xSemaphoreGive(sem);
    return false;
  }
  // NOTE: we don't give the semaphore back here because that is the job of
  // the ISR
  return true;
}

uint32_t Led::to_raw_duty(float duty_percent) const {
  return std::clamp(duty_percent, 0.0f, 100.0f) * max_raw_duty_ / 100.0f;
}

float Led::to_duty_percent(uint32_t raw_duty) const {
  return (float)raw_duty / (float)max_raw_duty_ * 100.0f;
}

int Led::get_channel_index(ledc_channel_t channel) const {
  for (int i = 0; i < channels_.size(); i++) {
    if (channels_[i].channel == channel) {
      return i;
    }
  }
  return -1;
}
