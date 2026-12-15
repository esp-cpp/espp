#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <utility>

#if defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#else
#include <condition_variable>
#endif

namespace espp {
/**
 * @brief Serializes the draws to an LCD panel whose transfers complete
 *        asynchronously, and attributes each completion to the draw that
 *        issued it.
 *
 * A panel transport such as the ESP-IDF MIPI-DSI DPI panel (with its DMA2D
 * copy) or an i80 panel IO reports every finished transfer through one
 * "color transfer done" callback, which cannot tell whose transfer it was. A
 * board that both flushes LVGL through the panel and lets the application
 * draw directly (write_lcd_lines()) must therefore not release LVGL
 * (lv_display_flush_ready()) from every completion: an application draw's
 * completion would release LVGL's flush while LVGL's buffer is still being
 * read, and LVGL would start rendering into it.
 *
 * LcdTransferGate keeps one transfer in flight at a time:
 *   - flush() issues an LVGL flush and leaves it in flight; only that
 *     transfer's completion calls the release function (LVGL can render the
 *     next area meanwhile, as with an unserialized asynchronous flush).
 *   - draw_and_wait() issues a draw and blocks until it completed, so the
 *     caller can reuse or free its buffer when it returns.
 *   - complete() is called from the transfer-done callback (an ISR, or the
 *     issuing task when the transport completes synchronously inside the
 *     draw call).
 * Before either issues a draw it waits for the transfer in flight, so
 * completions always arrive in issue order and are attributed correctly.
 *
 * The release function is called from complete(), i.e. possibly from an
 * ISR: it must be ISR-safe (lv_display_flush_ready() is: it only clears the
 * display's flushing flags).
 *
 * complete() (an inline function) and lv_display_flush_ready() live in
 * flash, not IRAM: the transfer-done ISR calling them must not run while the
 * flash cache is disabled, even when the callback itself is IRAM_ATTR. Do not
 * enable the transport's cache-safe ISR options (e.g.
 * CONFIG_LCD_DSI_ISR_CACHE_SAFE, CONFIG_DMA2D_ISR_IRAM_SAFE) for a panel
 * flushed through this gate; boards should refuse them with an #error.
 *
 * \section lcd_transfer_gate_ex1 Example
 * \code{.cpp}
 *   espp::LcdTransferGate gate_{[](void *disp) {
 *     lv_display_flush_ready(static_cast<lv_display_t *>(disp));
 *   }};
 *
 *   // LVGL flush callback
 *   gate_.flush(disp, [&]() {
 *     return esp_lcd_panel_draw_bitmap(panel, x1, y1, x2 + 1, y2 + 1, px_map) == ESP_OK;
 *   });
 *
 *   // application draw (returns once the panel no longer reads data)
 *   gate_.draw_and_wait([&]() {
 *     return esp_lcd_panel_draw_bitmap(panel, xs, ys, xe + 1, ye + 1, data) == ESP_OK;
 *   });
 *
 *   // the panel's transfer-done callback
 *   static bool IRAM_ATTR on_color_trans_done(esp_lcd_panel_handle_t, void *, void *ctx) {
 *     return static_cast<Board *>(ctx)->gate_.complete();
 *   }
 * \endcode
 */
class LcdTransferGate {
public:
  /// @brief Function releasing a flush, called from complete() (possibly in
  ///        an ISR) with the context passed to flush().
  using release_fn = void (*)(void *context);

  /// @brief Result of flush().
  enum class FlushResult {
    IN_FLIGHT, ///< Issued; complete() releases it when its transfer finishes.
    RELEASED,  ///< Not issued (the issue function failed), already released.
    DROPPED,   ///< A previous transfer is wedged: not issued, already released.
  };

  /// @brief Create a gate.
  /// @param release Function that releases a flush (e.g. calls
  ///        lv_display_flush_ready()); must be ISR-safe.
  /// @param timeout How long to wait for a transfer to complete before
  ///        treating it as wedged.
  explicit LcdTransferGate(release_fn release,
                           std::chrono::milliseconds timeout = std::chrono::milliseconds(200))
      : release_(release)
      , timeout_(timeout) {
#if defined(ESP_PLATFORM)
    done_ = xSemaphoreCreateBinaryStatic(&done_storage_);
#endif
  }

  LcdTransferGate(const LcdTransferGate &) = delete;
  LcdTransferGate &operator=(const LcdTransferGate &) = delete;

#if defined(ESP_PLATFORM)
  ~LcdTransferGate() { vSemaphoreDelete(done_); }
#endif

  /**
   * @brief Issue a flush and leave it in flight.
   * @details Waits for the transfer in flight (if any), then calls @p issue,
   *          which starts the transfer and returns true, or returns false if
   *          it failed (no completion will come). The release function is
   *          called with @p context exactly once: by complete() when this
   *          flush's transfer finishes, or before flush() returns if the
   *          flush was not issued. Work done in @p issue before it starts the
   *          transfer (e.g. rotating into a scratch buffer) runs after the
   *          previous transfer completed.
   * @param context Passed to the release function.
   * @param issue Callable returning bool; true if the transfer was started.
   * @return What happened to the flush.
   */
  template <typename Issue> FlushResult flush(void *context, Issue &&issue) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!wait_idle_locked()) {
      // The previous transfer is wedged: do not stack another one on it, but
      // keep the flush's owner (LVGL) alive.
      release_(context);
      return FlushResult::DROPPED;
    }
    // Publish the context before the pending flag (release), and both before
    // the transfer starts: a synchronous transport calls complete() from
    // inside issue().
    flush_context_ = context;
    flush_pending_.store(true, std::memory_order_release);
    in_flight_.store(true, std::memory_order_release);
    if (!std::forward<Issue>(issue)()) {
      in_flight_.store(false, std::memory_order_release);
      if (flush_pending_.exchange(false, std::memory_order_acq_rel)) {
        release_(context);
      }
      return FlushResult::RELEASED;
    }
    return FlushResult::IN_FLIGHT;
  }

  /**
   * @brief Issue a draw and wait for it to complete.
   * @details Waits for the transfer in flight (if any), calls @p issue (true:
   *          started, false: failed) and waits for its completion. The
   *          release function is never called for it.
   * @param issue Callable returning bool; true if the transfer was started.
   * @return True if the draw was issued and completed. False if the previous
   *         transfer is wedged (nothing issued), @p issue failed, or the draw
   *         did not complete within the timeout (the transport may then still
   *         read the caller's data; the next operation waits for it again).
   */
  template <typename Issue> bool draw_and_wait(Issue &&issue) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!wait_idle_locked()) {
      return false;
    }
    in_flight_.store(true, std::memory_order_release);
    if (!std::forward<Issue>(issue)()) {
      in_flight_.store(false, std::memory_order_release);
      return false;
    }
    return wait_idle_locked();
  }

  /**
   * @brief Wait until no transfer is in flight.
   * @return True if idle, false if the transfer in flight did not complete
   *         within the timeout.
   */
  bool wait_idle() {
    std::lock_guard<std::mutex> lock(mutex_);
    return wait_idle_locked();
  }

  /**
   * @brief Report that the transfer in flight completed.
   * @details Call from the transport's transfer-done callback, in an ISR or
   *          in the task that issued the transfer. Releases the flush if the
   *          transfer was a flush().
   * @return True if a higher-priority task was woken (return it from the
   *         ESP-IDF callback), false otherwise.
   */
  bool complete() {
    // acquire pairs with the release store of the flag in flush(), ordering
    // the context read after it
    if (flush_pending_.exchange(false, std::memory_order_acq_rel)) {
      release_(flush_context_);
    }
    // The in-flight flag is NOT cleared here: whoever consumes the token
    // clears it, so flag and token always agree.
#if defined(ESP_PLATFORM)
    BaseType_t woken = pdFALSE;
    if (xPortInIsrContext()) {
      xSemaphoreGiveFromISR(done_, &woken);
    } else {
      xSemaphoreGive(done_);
    }
    return woken == pdTRUE;
#else
    {
      std::lock_guard<std::mutex> lock(done_mutex_);
      done_token_ = true;
    }
    done_cv_.notify_all();
    return false;
#endif
  }

  /// @brief Whether a transfer is in flight (issued, completion not consumed).
  /// @return True if a transfer is in flight.
  bool in_flight() const { return in_flight_.load(std::memory_order_acquire); }

protected:
  bool wait_idle_locked() {
    if (!in_flight_.load(std::memory_order_acquire)) {
      return true;
    }
    if (!take_token()) {
      // Wedged: the transfer stays in flight (its token is still owed), so
      // the next operation waits for it again instead of attributing the late
      // completion to its own transfer.
      return false;
    }
    in_flight_.store(false, std::memory_order_release);
    return true;
  }

  bool take_token() {
#if defined(ESP_PLATFORM)
    auto ticks = pdMS_TO_TICKS(static_cast<uint32_t>(timeout_.count()));
    return xSemaphoreTake(done_, ticks > 0 ? ticks : 1) == pdTRUE;
#else
    std::unique_lock<std::mutex> lock(done_mutex_);
    if (!done_cv_.wait_for(lock, timeout_, [this] { return done_token_; })) {
      return false;
    }
    done_token_ = false;
    return true;
#endif
  }

  release_fn release_;
  std::chrono::milliseconds timeout_;
  std::mutex mutex_; // one issuer at a time (task context only)
  std::atomic<bool> in_flight_{false};
  std::atomic<bool> flush_pending_{false};
  void *flush_context_{nullptr};
#if defined(ESP_PLATFORM)
  StaticSemaphore_t done_storage_;
  SemaphoreHandle_t done_{nullptr};
#else
  std::mutex done_mutex_;
  std::condition_variable done_cv_;
  bool done_token_{false};
#endif
};
} // namespace espp
