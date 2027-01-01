#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>

#include "lvgl.h"
#include "sdkconfig.h"

#include "base_component.hpp"

namespace espp {
/**
 *  @brief Light wrapper around LVGL input device driver, specifically
 *         designed for encoders with a button.
 *  @details LVGL moves the focus between the objects of a group with an encoder,
 *           and its button clicks the one that has it. So make a group, add the
 *           objects to it, and give it to the encoder:
 *           <tt>lv_indev_set_group(input.get_encoder_input_device(), group)</tt>.
 */
class EncoderInput : public BaseComponent {
public:
  /**
   * @brief Function prototype for getting the latest input data from the
   *        encoder.
   * @param enc_diff How many steps the encoder has moved since the last call,
   *                 with the direction as the sign (pointer to data to be filled).
   * @param button_pressed Whether the button is pressed (pointer to data to be
   *                       filled).
   */
  typedef std::function<void(int *enc_diff, bool *button_pressed)> read_fn;

  /**
   *  @brief Configuration structure, containing the read function for the
   *         encoder itself.
   */
  struct Config {
    read_fn read; /**< Input function for the encoder and button itself. */
    Logger::Verbosity log_level{
        Logger::Verbosity::WARN}; /**< Log verbosity for the input driver.  */
  };

  /**
   * @brief Initialize and register the input drivers associated with the
   *        encoder.
   * @param config Configuration structure for the EncoderInput.
   */
  explicit EncoderInput(const Config &config)
      : BaseComponent("EncoderInput", config.log_level)
      , read_(config.read) {
    init();
  }

  /**
   * @brief Unregister the input drivers associated with the Encoder.
   */
  ~EncoderInput() {
    if (indev_encoder_) {
      lv_indev_delete(indev_encoder_);
    }
    if (indev_button_) {
      lv_indev_delete(indev_button_);
    }
  }

  /**
   * @brief Get the input device driver associated with the encoder.
   * @return The input device driver associated with the encoder.
   */
  lv_indev_t *get_encoder_input_device() { return indev_encoder_; }

  /**
   * @brief Get the input device driver associated with the button.
   * @return The input device driver associated with the button.
   */
  lv_indev_t *get_button_input_device() { return indev_button_; }

protected:
  static void encoder_read(lv_indev_t *drv, lv_indev_data_t *data) {
    EncoderInput *ei = (EncoderInput *)lv_indev_get_user_data(drv);
    if (ei) {
      ei->encoder_read_impl(data);
    }
  }

  void encoder_read_impl(lv_indev_data_t *data) {
    if (!read_) {
      logger_.error("Invalid read function!");
      return;
    }
    int enc_diff = 0;
    bool button_pressed = false;
    read_(&enc_diff, &button_pressed);
    button_pressed_ = button_pressed;
    data->state = button_pressed ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
    data->enc_diff = static_cast<int16_t>(std::clamp<int>(
        enc_diff, std::numeric_limits<int16_t>::min(), std::numeric_limits<int16_t>::max()));
  }

  static void button_read(lv_indev_t *drv, lv_indev_data_t *data) {
    const EncoderInput *ei = (const EncoderInput *)lv_indev_get_user_data(drv);
    if (ei) {
      ei->button_read_impl(data);
    }
  }

  void button_read_impl(lv_indev_data_t *data) const {
    data->state = button_pressed_ ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
  }

  void init() {
    logger_.info("Add encoder input device to LVGL");
    indev_encoder_ = lv_indev_create();
    if (!indev_encoder_) {
      logger_.error("Failed to register encoder input device!");
      return;
    }
    lv_indev_set_type(indev_encoder_, LV_INDEV_TYPE_ENCODER);
    lv_indev_set_read_cb(indev_encoder_, &EncoderInput::encoder_read);
    lv_indev_set_user_data(indev_encoder_, (void *)this);

    logger_.info("Add button input to LVGL");
    indev_button_ = lv_indev_create();
    if (!indev_button_) {
      logger_.error("Failed to register button input device!");
      return;
    }
    lv_indev_set_type(indev_button_, LV_INDEV_TYPE_BUTTON);
    lv_indev_set_read_cb(indev_button_, &EncoderInput::button_read);
    lv_indev_set_user_data(indev_button_, (void *)this);
  }

  read_fn read_;
  std::atomic<bool> button_pressed_{false};
  lv_indev_t *indev_encoder_{nullptr};
  lv_indev_t *indev_button_{nullptr};
};
} // namespace espp
