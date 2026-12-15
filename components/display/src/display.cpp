#include "display.hpp"

// LVGL has no public getter for a display's flushing state (or its flush wait
// callback), so this file reads them from LVGL's private display header. It
// is kept out of display.hpp so code including the public header does not
// depend on LVGL's internals. lv_display_private.h exists since LVGL 9.2 (the
// display component requires lvgl/lvgl >= 9.2.2).
#include <src/display/lv_display_private.h>

namespace espp::detail {

bool lvgl_wait_for_flush(lv_display_t *disp, uint32_t timeout_ms) {
  if (disp == nullptr) {
    return true;
  }
  if (disp->flush_wait_cb != nullptr) {
    // As LVGL does before flushing again: the wait callback blocks until the
    // flush is done (it may not use lv_display_flush_ready() at all, so the
    // flushing flag cannot be polled instead). It cannot be given a timeout.
    if (disp->flushing) {
      disp->flush_wait_cb(disp);
      disp->flushing = 0;
    }
    return true;
  }
  const TickType_t start = xTaskGetTickCount();
  while (disp->flushing) {
    if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(timeout_ms)) {
      return false;
    }
    vTaskDelay(1);
  }
  return true;
}

static void detached_flush_cb(lv_display_t *disp, const lv_area_t *, uint8_t *) {
  lv_display_flush_ready(disp);
}

void lvgl_detach_display(lv_display_t *disp) {
  if (disp == nullptr) {
    return;
  }
  // LVGL no longer refreshes it (its refresh would wait for the flushing flag
  // forever), nor calls back into the object that owned it.
  lv_display_delete_refr_timer(disp);
  lv_display_enable_invalidation(disp, false);
  lv_display_set_flush_cb(disp, detached_flush_cb);
  lv_display_set_flush_wait_cb(disp, nullptr);
  lv_display_set_user_data(disp, nullptr);
  // Make another display the default, as lv_display_delete() would. If there
  // is none, it stays the default: a late flush completion that calls
  // lv_display_flush_ready(lv_display_get_default()) then still writes to
  // this (leaked, valid) display rather than dereferencing nullptr.
  if (lv_display_get_default() == disp) {
    for (lv_display_t *d = lv_display_get_next(nullptr); d != nullptr; d = lv_display_get_next(d)) {
      if (d != disp) {
        lv_display_set_default(d);
        break;
      }
    }
  }
}

} // namespace espp::detail
