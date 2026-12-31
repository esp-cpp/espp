#include <algorithm>
#include <array>
#include <cstdio>
#include <span>

#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "dirty_regions.hpp"
#include "esp-box.hpp"
#include "panel.hpp"

namespace {
using namespace panel;

struct Touch {
  bool down;
  int x, y;
};

struct Frame {
  unsigned draw_us{}, submit_us{}, pixels{}, omitted{};
  unsigned work_us() const { return draw_us + submit_us; }
};

// Alternate strips so the previous DMA transfer can finish while we draw the next.
DMA_ATTR uint16_t buffers[2][kWidth * kRows];
class BoxDisplay {
public:
  bool ready() const { return renderer_.is_valid() && dirty_.is_valid(); }

  Frame show(const Panel &panel, const Results &results, bool testing = false) {
    const auto start = esp_timer_get_time();
    panel.draw(renderer_, results, testing);
    Frame frame{};
    frame.omitted = renderer_.counts().left_out;
    for (size_t i = 0; i < renderer_.strips(); ++i) {
      if (!renderer_.has_changed(i))
        continue;
      const std::span<uint16_t> pixels(buffers[next_]);
      if (!renderer_.render(i, pixels)) {
        ++frame.omitted;
        continue;
      }
      const auto regions = dirty_.take(i, pixels);
      if (regions.empty())
        continue;
      const auto submit = esp_timer_get_time();
      for (const auto &region : regions)
        EspBox::get().write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                                      region.y + region.height - 1, region.bytes(), 0);
      frame.submit_us += esp_timer_get_time() - submit;
      frame.pixels += regions.count();
      next_ ^= 1;
    }
    frame.draw_us = esp_timer_get_time() - start - frame.submit_us;
    return frame;
  }

private:
  Renderer renderer_{kConfig};
  DirtyRegions dirty_{
      {.width = kWidth, .height = kHeight, .strip_height = kRows, .swap_bytes = true}};
  size_t next_{};
};

/// Repeat the same 48 animation steps on each run. Exclude the page transition from the mean.
void benchmark(BoxDisplay &display, Results &results) {
  constexpr unsigned frames = 48;
  for (size_t i = 0; i < results.size(); ++i) {
    Panel scene;
    scene.select(kPages[i].id);
    const auto transition = display.show(scene, results, true);
    vTaskDelay(pdMS_TO_TICKS(25));
    std::array<unsigned, frames> times{};
    unsigned draw = 0, submit = 0, pixels = 0, over = 0, omitted = transition.omitted;
    for (auto &time : times) {
      scene.advance(33);
      const auto frame = display.show(scene, results, true);
      time = frame.work_us();
      draw += frame.draw_us;
      submit += frame.submit_us;
      pixels += frame.pixels;
      omitted += frame.omitted;
      over += time > 33333;
      vTaskDelay(1);
    }
    std::sort(times.begin(), times.end());
    results[i] = {(draw + submit) / frames, pixels / frames};
    const auto idle = display.show(scene, results, true);
    std::printf("LCARS %s n=%u first_us=%u draw_us=%u submit_us=%u mean_us=%u p95_us=%u "
                "max_us=%u pixels=%u over_33ms=%u idle_pixels=%u omitted=%u\n",
                kPages[i].title.data(), frames, transition.work_us(), draw / frames,
                submit / frames, results[i].work_us, times[(frames * 95 + 99) / 100 - 1],
                times.back(), results[i].pixels, over, idle.pixels, omitted + idle.omitted);
  }
}
} // namespace

extern "C" void app_main(void) {
  auto &box = EspBox::get();
  if (box.box_type() == EspBox::BoxType::UNKNOWN) {
    std::puts("LCARS: could not detect an ESP32-S3-BOX or ESP32-S3-BOX-3");
    return;
  }
  if (!box.initialize_lcd()) {
    std::puts("LCARS: could not initialize the LCD");
    return;
  }
  static BoxDisplay display;
  static Results results{};
  static Panel panel;
  static QueueHandle_t events = xQueueCreate(12, sizeof(Touch));
  if (!display.ready() || !events) {
    std::puts("LCARS: insufficient memory");
    return;
  }
  // The touch callback runs on the board's interrupt task. Queue the two edges, keeping
  // the last valid position because a release may have no coordinates.
  if (!box.initialize_touch([&box](const auto &data) {
        static Touch last{};
        const auto at = box.touchpad_convert(data);
        const bool down = at.num_touch_points > 0;
        if (down) {
          last.x = at.x;
          last.y = at.y;
        }
        if (last.down != down) {
          last.down = down;
          xQueueSend(events, &last, 0);
        }
      })) {
    std::puts("LCARS: could not initialize the touch controller");
    return;
  }
  std::printf("LCARS: %s LCD 320x240 and touch ready\n",
              box.box_type() == EspBox::BoxType::BOX3 ? "ESP32-S3-BOX-3" : "ESP32-S3-BOX");
  benchmark(display, results);
  xQueueReset(events);
  std::printf("LCARS: interactive, internal free=%u bytes\n",
              unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
  auto last = esp_timer_get_time();
  unsigned pictures = 0;
  auto started = last;
  auto deadline = last;
  constexpr int64_t period_us = 1000000 / 30;
  while (true) {
    const auto now = esp_timer_get_time();
    panel.advance(static_cast<unsigned>(now / 1000 - last / 1000));
    last = now;
    const auto frame = display.show(panel, results);
    if (frame.omitted)
      std::printf("LCARS: omitted %u commands\n", frame.omitted);
    ++pictures;
    if (now - started >= 5000000) {
      std::printf("LCARS: page=%u frames=%u elapsed_ms=%u stack_free=%u\n",
                  unsigned(panel.page()) + 1, pictures, unsigned((now - started) / 1000),
                  unsigned(uxTaskGetStackHighWaterMark(nullptr)));
      pictures = 0;
      started = now;
    }
    // Wake immediately for touches. The Timing page and a held sweep need no periodic work.
    const bool idle = panel.held() || panel.page() == Page::Timing;
    deadline += period_us;
    const auto remaining = deadline - esp_timer_get_time();
    if (remaining <= 0)
      deadline = esp_timer_get_time();
    const TickType_t wait =
        idle ? portMAX_DELAY
             : std::max<TickType_t>(1,
                                    pdMS_TO_TICKS((std::max<int64_t>(0, remaining) + 999) / 1000));
    Touch touch{};
    if (xQueueReceive(events, &touch, wait) == pdTRUE) {
      const bool test = panel.touch(touch.down, touch.x, touch.y);
      std::printf("LCARS: touch %s x=%d y=%d page=%u\n", touch.down ? "down" : "up", touch.x,
                  touch.y, unsigned(panel.page()) + 1);
      if (test) {
        benchmark(display, results);
        xQueueReset(events);
      }
      deadline = esp_timer_get_time();
    }
  }
}
