#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include <lvgl.h>
#include <sdkconfig.h>

#include <driver/gpio.h>
#include <esp_heap_caps.h>

#include "base_component.hpp"
#include "led.hpp"
#include "task.hpp"

namespace espp {

namespace detail {
/**
 * @brief Wait for a flush of the LVGL display still in progress, if any, as
 *        LVGL does before flushing again: with the display's flush wait
 *        callback if it has one (which blocks until the flush is done, with
 *        no timeout, as in LVGL), else until lv_display_flush_ready() clears
 *        the display's flushing flag.
 * @note Implemented in display.cpp, which reads the display's flushing state
 *       from LVGL's private display header (LVGL has no public getter).
 * @param disp The LVGL display.
 * @param timeout_ms How long to wait for the flushing flag to clear.
 * @return True if no flush is in progress any more.
 */
bool lvgl_wait_for_flush(lv_display_t *disp, uint32_t timeout_ms);

/**
 * @brief Detach an LVGL display that cannot be deleted (a flush is still in
 *        progress) from its owner, so it can be leaked safely: LVGL stops
 *        refreshing it, its flush callback only marks the flush ready, its
 *        user data is cleared, and another display, if any, becomes the
 *        default one. The caller removes its own event callbacks.
 * @param disp The LVGL display.
 */
void lvgl_detach_display(lv_display_t *disp);
} // namespace detail

/**
 *  @brief Possible orientations of the display.
 */
enum class DisplayRotation : uint8_t { LANDSCAPE, PORTRAIT, LANDSCAPE_INVERTED, PORTRAIT_INVERTED };

/**
 *  @brief Signals used by LVGL to let the post_transfer_callback know
 *         whether or not to call lv_disp_flush_ready.
 */
enum class DisplaySignal : uint32_t { NONE, FLUSH };

/**
 * @brief Wrapper class around LVGL display buffer and display driver.
 *
 *  Optionally allocates and owns the memory associated with the pixel display
 *  buffers. Initializes the LVGL subsystem.
 *
 *  For more information, see
 *  https://docs.lvgl.io/9.1/porting/display.html#display-interface
 *
 * @tparam Pixel The pixel format to be used for the display. This allows the class to be used with
 * displays of different color depths and formats.
 */
template <typename Pixel> class Display : public BaseComponent {
public:
  /**
   * @brief Callback for lvgl to flush segments of pixel data from the pixel
   *        buffers to the display.
   * @param disp The display to flush data to.
   * @param area The area of the display to flush data to.
   * @param color_map The color data to flush to the display.
   */
  typedef std::function<void(lv_display_t *disp, const lv_area_t *area, uint8_t *color_map)>
      flush_fn;

  /**
   * @brief Callback for lvgl event handler to reconfigure the display hardware.
   * @param rotation The new rotation setting for the display.
   */
  typedef std::function<void(const DisplayRotation &rotation)> rotation_fn;

  /**
   * @brief Callback for setting the display brightness.
   * @param brightness Brightness value between 0.0 and 1.0.
   */
  typedef std::function<void(float brightness)> set_brightness_fn;

  /**
   * @brief Callback for getting the display brightness.
   * @return float Brightness value between 0.0 and 1.0.
   */
  typedef std::function<float()> get_brightness_fn;

  /**
   * @brief Base component configuration for LVGL.
   */
  struct LvglConfig {
    size_t width;            /**< Width of th display, in pixels. */
    size_t height;           /**< Height of the display, in pixels. */
    flush_fn flush_callback; /**< Function provided to LVGL for it to flush data to the display. */
    rotation_fn rotation_callback{
        nullptr}; /**< Optional function used to configure display with new rotation setting. */
    DisplayRotation rotation{
        DisplayRotation::LANDSCAPE}; /**< Default / Initial rotation of the display. */
  };

  /**
   * @brief OLED specific configuration.
   */
  struct OledConfig {
    set_brightness_fn set_brightness_callback{
        nullptr}; /**< Callback for setting the display brightness */
    get_brightness_fn get_brightness_callback{nullptr}; /**< Callback for getting the display
                                            brightness. */
  };

  /**
   * @brief LCD specific configuration.
   */
  struct LcdConfig {
    gpio_num_t backlight_pin{GPIO_NUM_NC}; /**< GPIO pin for the backlight. */
    bool backlight_on_value{
        true}; /**< Value to write to the backlight pin to turn the backlight on. */
  };

  /**
   * @brief Used if you want the Display to manage the allocation / lifecycle
   * of the display buffer memory itself.
   */
  struct DynamicMemoryConfig {
    size_t pixel_buffer_size; /**< Size of the display buffer in pixels. */
    bool double_buffered{
        true}; /**< Whether to use double buffered rendering (two display buffers) or not. */
    uint32_t allocation_flags{
        MALLOC_CAP_8BIT |
        MALLOC_CAP_DMA}; /**< For configuring how the display buffer is allocated*/
  };

  /**
   * @brief Used if you want to manage allocation / lifecycle of the display
   * buffer memory separately from this class. This structure allows you to
   * configure the Display with up to two display buffers.
   * \note The buffers must be aligned to LV_DRAW_BUF_ALIGN (see
   *       vram_alignment()), or LVGL will not use them.
   */
  struct StaticMemoryConfig {
    size_t pixel_buffer_size; /**< Size of the display buffer in pixels. */
    Pixel *vram0{nullptr};    /**< Pointer to display buffer 1, that lvgl will use. */
    Pixel *vram1{nullptr}; /**< Optional pointer to display buffer 2 (if double buffered), that lvgl
                           will use. */
  };

  /**
   * @brief Initialize LVGL.
   * @param lvgl_conf LVGL Configuration, including display size, flush callback and optional
   * rotation callback.
   * @param lcd_config LCD specific configuration.
   * @param mem_conf Static memory configuration.
   * @param log_level The verbosity level for the Display logger_.
   */
  explicit Display(const LvglConfig &lvgl_conf, const LcdConfig &lcd_config,
                   const StaticMemoryConfig &mem_conf,
                   const Logger::Verbosity log_level = Logger::Verbosity::WARN)
      : BaseComponent("Display", log_level)
      , width_(lvgl_conf.width)
      , height_(lvgl_conf.height)
      , display_buffer_px_size_(mem_conf.pixel_buffer_size)
      , vram_0_(mem_conf.vram0)
      , vram_1_(mem_conf.vram1) {
    init_backlight(lcd_config.backlight_pin, lcd_config.backlight_on_value);
    init_gfx(lvgl_conf.flush_callback, lvgl_conf.rotation_callback, lvgl_conf.rotation);
    set_brightness(1.0);
  }

  /**
   * @brief Allocate the display buffers and initialize LVGL.
   * @param lvgl_conf LVGL Configuration, including display size, flush callback and optional
   * rotation callback.
   * @param lcd_config LCD specific configuration.
   * @param mem_conf Dynamic memory configuration.
   * @param log_level The verbosity level for the Display logger_.
   */
  explicit Display(const LvglConfig &lvgl_conf, const LcdConfig &lcd_config,
                   const DynamicMemoryConfig &mem_conf,
                   const Logger::Verbosity log_level = Logger::Verbosity::WARN)
      : BaseComponent("Display", log_level)
      , width_(lvgl_conf.width)
      , height_(lvgl_conf.height)
      , display_buffer_px_size_(mem_conf.pixel_buffer_size) {
    init_memory(mem_conf.double_buffered, mem_conf.allocation_flags);
    init_backlight(lcd_config.backlight_pin, lcd_config.backlight_on_value);
    init_gfx(lvgl_conf.flush_callback, lvgl_conf.rotation_callback, lvgl_conf.rotation);
    set_brightness(1.0);
  }

  /**
   * @brief Initialize LVGL.
   * @param lvgl_conf LVGL Configuration, including display size, flush callback and optional
   * rotation callback.
   * @param oled_config OLED specific configuration.
   * @param mem_conf Static memory configuration.
   * @param log_level The verbosity level for the Display logger_.
   */
  explicit Display(const LvglConfig &lvgl_conf, const OledConfig &oled_config,
                   const StaticMemoryConfig &mem_conf,
                   const Logger::Verbosity log_level = Logger::Verbosity::WARN)
      : BaseComponent("Display", log_level)
      , width_(lvgl_conf.width)
      , height_(lvgl_conf.height)
      , display_buffer_px_size_(mem_conf.pixel_buffer_size)
      , vram_0_(mem_conf.vram0)
      , vram_1_(mem_conf.vram1)
      , set_brightness_(oled_config.set_brightness_callback)
      , get_brightness_(oled_config.get_brightness_callback) {
    init_gfx(lvgl_conf.flush_callback, lvgl_conf.rotation_callback, lvgl_conf.rotation);
    set_brightness(1.0);
  }

  /**
   * @brief Allocate the display buffers then initialize LVGL.
   * @param lvgl_conf LVGL Configuration, including display size, flush callback and optional
   * rotation callback.
   * @param oled_config OLED specific configuration.
   * @param mem_conf Dynamic memory configuration.
   * @param log_level The verbosity level for the Display logger_.
   */
  explicit Display(const LvglConfig &lvgl_conf, const OledConfig &oled_config,
                   const DynamicMemoryConfig &mem_conf,
                   const Logger::Verbosity log_level = Logger::Verbosity::WARN)
      : BaseComponent("Display", log_level)
      , width_(lvgl_conf.width)
      , height_(lvgl_conf.height)
      , display_buffer_px_size_(mem_conf.pixel_buffer_size)
      , set_brightness_(oled_config.set_brightness_callback)
      , get_brightness_(oled_config.get_brightness_callback) {
    init_memory(mem_conf.double_buffered, mem_conf.allocation_flags);
    init_gfx(lvgl_conf.flush_callback, lvgl_conf.rotation_callback, lvgl_conf.rotation);
    set_brightness(1.0);
  }

  /**
   * @brief Delete the LVGL display, then free the display buffer memory.
   * @details Waits (up to flush_timeout_ms()) for a flush that is still in
   *          progress, since the transfer reads the display buffers and its
   *          completion calls lv_display_flush_ready() on the LVGL display.
   *          Then deletes the LVGL display (and with it its screens and the
   *          objects on them, its event callbacks and its user data pointing
   *          to this object), so LVGL never uses this object or the buffers
   *          again; another display, if any, becomes the default display.
   *
   *          If the flush does not finish in time, the LVGL display and the
   *          buffers are leaked instead, since the transfer may still read
   *          the buffers and its completion may still write the display
   *          (possibly through lv_display_get_default()). The leaked display
   *          is detached from this object: LVGL no longer refreshes it, its
   *          flush and event callbacks and user data no longer point here,
   *          and another display, if any, becomes the default display.
   * @note If the display has a flush wait callback (lv_display_set_flush_wait_cb()),
   *       it is called as LVGL calls it, with no timeout.
   * @warning Stop whatever runs the LVGL timer handler (lv_timer_handler())
   *          for this display, and delete the LVGL objects you hold pointers
   *          to (or stop using them), before destroying the Display. Also
   *          stop the flushes (let the last transfer complete, and stop the
   *          code that completes them) first: a completion that arrives after
   *          the timeout leaks the display.
   */
  ~Display() {
    if (display_ != nullptr) {
      if (!detail::lvgl_wait_for_flush(display_, flush_timeout_ms())) {
        logger_.error("Flush still in progress after {} ms: leaking the LVGL display and its "
                      "buffers. Stop the flushes before destroying the Display.",
                      flush_timeout_ms());
        lv_display_remove_event_cb_with_user_data(display_, event_cb, this);
        detail::lvgl_detach_display(display_);
        display_ = nullptr;
        vram_0_ = nullptr;
        vram_1_ = nullptr;
        return;
      }
      lv_display_delete(display_);
      display_ = nullptr;
    }
    if (created_vram_) {
      heap_caps_free(vram_0_);
      heap_caps_free(vram_1_);
    }
    vram_0_ = nullptr;
    vram_1_ = nullptr;
  }

  // LVGL holds a pointer to this object (the display's user data and event
  // callback), and the object owns the display buffers.
  Display(const Display &) = delete;
  Display &operator=(const Display &) = delete;
  Display(Display &&) = delete;
  Display &operator=(Display &&) = delete;

  /**
   * @brief How long the destructor waits for a flush still in progress.
   * @return The timeout, in milliseconds.
   */
  static constexpr uint32_t flush_timeout_ms() { return 1000; }

  /**
   * @brief Return the configured width of the display in pixels.
   * @return size_t width of the display.
   */
  size_t width() const { return width_; }

  /**
   * @brief Return the configured height of the display in pixels.
   * @return size_t height of the display.
   */
  size_t height() const { return height_; }

  /**
   * @brief Set the brightness of the display.
   * @param brightness Brightness value between 0.0 and 1.0.
   */
  void set_brightness(float brightness) {
    if (backlight_) {
      brightness = std::clamp(brightness, 0.0f, 1.0f);
      backlight_->set_duty(led_channel_configs_[0].channel, brightness * 100.0f);
    }
    if (set_brightness_ != nullptr) {
      set_brightness_(brightness);
    }
  }

  /**
   * @brief Get the brightness of the display.
   * @return float Brightness value between 0.0 and 1.0.
   */
  float get_brightness() const {
    if (backlight_) {
      auto maybe_duty = backlight_->get_duty(led_channel_configs_[0].channel);
      if (maybe_duty.has_value()) {
        return maybe_duty.value() / 100.0f;
      }
    }
    if (get_brightness_ != nullptr) {
      return get_brightness_();
    }
    return 0.0f;
  }

  /**
   * @brief Force a redraw / refresh of the display.
   *
   * @note This is mainly useful after you have called pause() on the display
   *       (to draw to it with something other than LVGL) and want to switch
   *       back to the LVGL gui. Normally you should not call this function.
   */
  void force_refresh() const { lv_obj_invalidate(lv_scr_act()); }

  /**
   * @brief Get pointer to main display buffer for custom writing.
   * @return uint16_t* Pointer to the main display buffer.
   */
  Pixel *vram0() { return vram_0_; }

  /**
   * @brief Get pointer to secondary display buffer for custom writing.
   * @return uint16_t* Pointer to the secondary display buffer.
   */
  Pixel *vram1() { return vram_1_; }

  /**
   * @brief Return the number of pixels that vram() can hold.
   * @return size_t Number of pixels that fit in the display buffer.
   */
  size_t vram_size_px() const { return display_buffer_px_size_; }

  /**
   * @brief Return the number of bytes that vram() can hold.
   * @return size_t Number of bytes that fit in the display buffer.
   */
  size_t vram_size_bytes() const { return display_buffer_px_size_ * sizeof(Pixel); }

  /**
   * @brief The alignment of the display buffers: LV_DRAW_BUF_ALIGN, which LVGL
   *        requires of the buffers given to lv_display_set_buffers() (it
   *        refuses others, and the display then draws nothing). LVGL's PPA
   *        draw unit on the ESP32-P4 (LV_USE_PPA), for example, needs it to be
   *        the data cache line size.
   */
  static constexpr size_t vram_alignment() {
    // (heap_caps_aligned_alloc() takes a power of two of at least a pointer)
    return LV_DRAW_BUF_ALIGN < sizeof(void *) ? sizeof(void *) : LV_DRAW_BUF_ALIGN;
  }

  /**
   * @brief Set the rotation of the display.
   * @note This function is called by the event handler when the display
   *       resolution changes, so that the display hardware can be reconfigured
   *       to match the new software rotation setting.
   * @param rotation The new rotation setting for the display.
   */
  void set_rotation(DisplayRotation rotation) {
    if (rotation_callback_ != nullptr) {
      rotation_callback_(rotation);
    }
  }

  /**
   * @brief Flush the data to the display.
   * @warning This function is called by the LVGL flush callback, so it is
   *          recommended to not call this function directly.
   * @param disp The display to flush data to.
   * @param area The area of the display to flush data to.
   * @param color_map The color data to flush to the display.
   */
  void flush(lv_display_t *disp, const lv_area_t *area, uint8_t *color_map) {
    if (flush_callback_ != nullptr) {
      flush_callback_(disp, area, color_map);
    }
  }

  /**
   * @brief Notify LVGL that the flush operation is complete.
   */
  void notify_flush_ready() {
    if (display_ != nullptr) {
      lv_disp_flush_ready(display_);
    }
  }

  /**
   * @brief Get pointer to the LVGL display object.
   * @return lv_display_t* Pointer to the LVGL display object.
   */
  lv_display_t *get_lvgl_display() const { return display_; }

protected:
  /**
   * @brief LVGL event handler.
   * @param event The event to handle.
   */
  static void event_cb(lv_event_t *event) {
    if (lv_event_get_code(event) == LV_EVENT_RESOLUTION_CHANGED) {
      // Use the display that emitted the event and the Display registered
      // with the callback (init_gfx()), not the global default display: with
      // several displays the default may be another one, whose rotation would
      // then be applied to this one's hardware.
      auto *lv_disp = static_cast<lv_display_t *>(lv_event_get_current_target(event));
      auto *display = static_cast<Display *>(lv_event_get_user_data(event));
      if (lv_disp != nullptr && display != nullptr) {
        display->set_rotation(static_cast<DisplayRotation>(lv_display_get_rotation(lv_disp)));
      }
    }
  };

  /**
   * @brief Callback for the LVGL flush function to call when it needs to flush
   *        data to the display.
   * @param disp The display to flush data to.
   * @param area The area of the display to flush data to.
   * @param color_map The color data to flush to the display.
   */
  static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *color_map) {
    // use the display to call the registered flush callback appropriately
    auto display = static_cast<Display *>(lv_display_get_user_data(disp));
    if (display != nullptr) {
      display->flush(disp, area, color_map);
    }
  }

  /**
   * @brief Initialize the lvgl subsystem, display buffer configuration, and
   *        display driver.
   * @param flush_callback Callback used to flush color data to the display.
   * @param rotation_callback function to call in the event handler on rotation change.
   * @param rotation Default / initial rotation of the display.
   */
  void init_gfx(const flush_fn flush_callback, const rotation_fn rotation_callback,
                DisplayRotation rotation) {
    // save the callbacks
    if (flush_callback == nullptr) {
      logger_.error("No flush callback provided, cannot initialize display!");
      assert(false); // cannot continue without a flush callback
    }
    flush_callback_ = flush_callback;
    if (rotation_callback == nullptr) {
      logger_.warn("No rotation callback provided, resolution changed event will not automatically "
                   "update the display hardware rotation.");
    }
    rotation_callback_ = rotation_callback;

    lv_init();

    lv_tick_set_cb(xTaskGetTickCount);

    lv_delay_set_cb(vTaskDelay_wrapper);

    display_ = lv_display_create(width_, height_);
    // store a pointer to this object in the display user data, so that we can
    // access it in the flush callback
    lv_display_set_user_data(display_, this);

    // Configure the lvgl display buffer with our pixel buffers. LVGL refuses
    // buffers that are not aligned to LV_DRAW_BUF_ALIGN (the ones allocated
    // here are; a StaticMemoryConfig's may not be), and then draws nothing.
    for (const Pixel *buf : {vram_0_, vram_1_}) {
      if (buf != nullptr && reinterpret_cast<uintptr_t>(buf) % LV_DRAW_BUF_ALIGN != 0) {
        logger_.error("Display buffer {} is not aligned to LV_DRAW_BUF_ALIGN ({} bytes): LVGL "
                      "will not use it",
                      static_cast<const void *>(buf), LV_DRAW_BUF_ALIGN);
      }
    }
    lv_display_set_buffers(display_, vram_0_, vram_1_, vram_size_bytes(),
                           LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(display_, Display::flush_cb);

    lv_display_add_event_cb(display_, event_cb, LV_EVENT_RESOLUTION_CHANGED, this);

    lv_display_set_rotation(display_, static_cast<lv_display_rotation_t>(rotation));

    // Setting as default display, allows the use of lv_disp_get_default()
    lv_display_set_default(display_);
  }

  /**
   * @brief Initialize the PWM controlled backlight.
   * @param backlight_pin GPIO pin for the backlight. Does check for GPIO_NUM_NC.
   * @param backlight_on_value Value to write to the backlight pin to turn the backlight on.
   */
  void init_backlight(const gpio_num_t backlight_pin, const bool backlight_on_value) {
    if (backlight_pin != GPIO_NUM_NC) {
      led_channel_configs_.push_back({.gpio = static_cast<size_t>(backlight_pin),
                                      .channel = LEDC_CHANNEL_0,
                                      .timer = LEDC_TIMER_0,
                                      .output_invert = !backlight_on_value});

      backlight_ = std::make_unique<Led>((Led::Config{.timer = LEDC_TIMER_0,
                                                      .frequency_hz = 5000,
                                                      .channels = led_channel_configs_,
                                                      .duty_resolution = LEDC_TIMER_10_BIT}));
    } else {
      if (set_brightness_ == nullptr || get_brightness_ == nullptr) {
        logger_.warn("No backlight pin provided and no brightness control callbacks provided!");
      }
    }
  }

  /**
   * @brief Allocate one display buffer, aligned to vram_alignment(), its size
   *        rounded up to a multiple of it (so no other allocation shares its
   *        last cache line: DMA engines and cache syncs work in whole lines).
   * @param allocation_flags Flags passed to heap_caps_aligned_alloc.
   * @return The buffer, or nullptr if it could not be allocated.
   */
  Pixel *allocate_vram(const uint32_t allocation_flags) const {
    constexpr size_t align = vram_alignment();
    const size_t bytes = (vram_size_bytes() + align - 1) / align * align;
    return static_cast<Pixel *>(heap_caps_aligned_alloc(align, bytes, allocation_flags));
  }

  /**
   * @brief Allocate the display buffer(s), aligned to vram_alignment().
   * @param double_buffered Whether to use double buffered rendering or not, will allocate a second
   * buffer if true.
   * @param allocation_flags Flags passed to heap_caps_aligned_alloc for memory allocation.
   */
  void init_memory(const bool double_buffered, const uint32_t allocation_flags) {
    vram_0_ = allocate_vram(allocation_flags);
    assert(vram_0_ != NULL && "Failed to allocate display buffer vram_0");
    if (double_buffered) {
      vram_1_ = allocate_vram(allocation_flags);
      assert(vram_1_ != NULL && "Failed to allocate display buffer vram_1");
    }
    created_vram_ = true;
  }

  /**
   * @brief Wrapper around vTaskDelay, to pass to LVGL.
   *        If not, LVGL will do random math as to delay the task instead.
   * @param ms The number of milliseconds to delay.
   */
  static void vTaskDelay_wrapper(const uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

  size_t width_;
  size_t height_;
  flush_fn flush_callback_{nullptr};
  rotation_fn rotation_callback_{nullptr};
  size_t display_buffer_px_size_;
  Pixel *vram_0_{nullptr};
  Pixel *vram_1_{nullptr};
  bool created_vram_{false};
  std::vector<Led::ChannelConfig> led_channel_configs_;
  std::unique_ptr<Led> backlight_{nullptr};
  lv_display_t *display_{nullptr};
  set_brightness_fn set_brightness_{nullptr};
  get_brightness_fn get_brightness_{nullptr};
};
} // namespace espp
