#include "bldc_driver.hpp"

#include "esp_attr.h"

std::atomic<uint32_t> espp::BldcDriver::used_groups_{0};

bool IRAM_ATTR espp::BldcDriver::on_timer_full(mcpwm_timer_handle_t,
                                               const mcpwm_timer_event_data_t *, void *user_ctx) {
  auto *self = static_cast<BldcDriver *>(user_ctx);
  if (self) {
    portENTER_CRITICAL_ISR(&self->sample_callback_lock_);
    if (self->pwm_sample_callback_) {
      self->pwm_sample_callback_();
    }
    portEXIT_CRITICAL_ISR(&self->sample_callback_lock_);
  }
  // we did not wake a higher priority task
  return false;
}
