#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>

#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "dirty_regions.hpp"
#include "esp-box.hpp"
#include "logger.hpp"
#include "render2d.hpp"
#include "task.hpp"

#include "table.hpp"

namespace render2d = espp::render2d;
using pinball::Table;

namespace {
constexpr int kStripHeight = 24;

/// How long the parts of a picture took, added up, us.
struct Times {
  std::atomic<uint32_t> playing{0}, placing{0}, waiting{0};
  std::array<std::atomic<uint32_t>, 2> making{}, sending{};
  std::atomic<uint32_t> strips{0}, pixels{0}; ///< how many were made, and sent
};

uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time()); }
} // namespace

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Pinball", .level = espp::Logger::Verbosity::INFO});

  auto &box = espp::EspBox::get();
  box.set_log_level(espp::Logger::Verbosity::WARN);
  if (!box.initialize_lcd()) {
    logger.error("Could not initialize the display");
    return;
  }
  const bool has_imu = box.initialize_imu();
  if (!has_imu)
    logger.warn("No motion sensor: the table can not be tilted");

  render2d::Renderer renderer({.width = Table::kWidth,
                               .height = Table::kHeight,
                               .strip_height = kStripHeight,
                               .max_things = 160,
                               .max_corners = 400,
                               .background = render2d::rgb565(16, 14, 34)});
  espp::DirtyRegions dirty({.width = Table::kWidth,
                            .height = Table::kHeight,
                            .strip_height = kStripHeight,
                            .swap_bytes = true});
  // Two buffers for each core: while one is on its way to the display it fills the other
  std::array<std::array<uint16_t *, 2>, 2> buffers{};
  bool enough = renderer.is_valid() && dirty.is_valid();
  for (auto &pair : buffers) {
    for (auto &buffer : pair) {
      buffer = static_cast<uint16_t *>(heap_caps_aligned_alloc(
          16, renderer.strip_pixels() * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
      enough = enough && buffer != nullptr;
    }
  }
  if (!enough) {
    logger.error("There is not enough internal memory");
    return;
  }

  // The left half of the display is the left flipper and the right half the right one, and two
  // fingers are both. Where one comes down it also shoots the ball in, as the button does
  std::atomic<bool> left{false}, right{false}, start{false};
  if (!box.initialize_touch([&](const auto &touch) {
        static bool was_down = false, was_pressed = false;
        const auto at = box.touchpad_convert(touch);
        const bool down = at.num_touch_points > 0, two = at.num_touch_points > 1,
                   on_left = at.x < Table::kWidth / 2, pressed = at.btn_state != 0;
        left = down && (two || on_left);
        right = down && (two || !on_left);
        if ((down && !was_down) || (pressed && !was_pressed))
          start = true;
        was_down = down;
        was_pressed = pressed;
      }))
    logger.warn("No touchscreen");
  box.initialize_boot_button([&](const auto &event) {
    if (event.active)
      start = true;
  });

  // Each core makes strips and sends them, whichever is next, until there are none left. Those in
  // which nothing has changed are on the display already
  Times times;
  std::atomic<size_t> next_strip{0};
  std::mutex display;
  std::array<size_t, 2> next_buffer{}; // it goes on to the next picture
  const auto make_strips = [&](size_t core) {
    size_t &next = next_buffer[core];
    for (size_t strip; (strip = next_strip++) < renderer.strips();) {
      if (!renderer.has_changed(strip))
        continue;
      const uint32_t begun = now();
      const std::span<uint16_t> pixels(buffers[core][next], renderer.strip_pixels());
      renderer.render(strip, pixels);
      const auto regions = dirty.take(strip, pixels);
      const uint32_t made = now();
      times.making[core] += made - begun;
      times.strips++;
      if (regions.empty())
        continue;
      {
        std::scoped_lock lock(display);
        // (this waits until what was sent before is on the display, and not for the last of these)
        for (const auto &region : regions)
          box.write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                              region.y + region.height - 1, region.bytes(), 0);
      }
      next ^= 1;
      times.sending[core] += now() - made;
      times.pixels += static_cast<uint32_t>(regions.count());
    }
  };
  SemaphoreHandle_t begin = xSemaphoreCreateBinary(), done = xSemaphoreCreateBinary();
  espp::Task other_core(
      {.callback =
           [&](auto &, auto &, auto &) {
             if (xSemaphoreTake(begin, pdMS_TO_TICKS(100)) == pdTRUE) {
               make_strips(1);
               xSemaphoreGive(done);
             }
             return false;
           },
       .task_config = {.name = "strips", .stack_size_bytes = 4096, .priority = 5, .core_id = 1}});
  other_core.start();

  static Table table;
  pinball::Controls controls;
  render2d::Vector level; // how it is held, which goes slowly after how it is
  bool has_level = false;
  uint32_t last = now(), since = last;
  int pictures = 0;
  while (true) {
    // The picture is placed, and the other core begins to make it. Meanwhile this one lets time go
    // on for the next, and then helps with what is left
    const uint32_t begun = now();
    table.draw(renderer);
    const uint32_t placed = now();
    next_strip = 0;
    xSemaphoreGive(begin);

    controls.left = left;
    controls.right = right;
    controls.start = start.exchange(false);
    if (has_imu) {
      std::error_code ec;
      // in g and against gravity, x to the right and y down
      const auto felt = box.imu()->read_accelerometer(ec);
      if (!ec) {
        const render2d::Vector down(-felt.x, felt.y);
        level = has_level ? level + (down - level) * 0.005f : down;
        has_level = true;
        const auto limited = [](float v) { return std::clamp(v * 1.5f, -1.0f, 1.0f); };
        controls.tilt =
            render2d::Vector(limited(down.x() - level.x()), limited(down.y() - level.y()));
      }
    }
    // as long as the last picture took
    table.advance(std::min(static_cast<float>(begun - last) / 1e6f, 0.05f), controls);
    last = begun;
    const uint32_t played = now();
    make_strips(0);
    const uint32_t helped = now();
    xSemaphoreTake(done, portMAX_DELAY);
    times.placing += placed - begun;
    times.playing += played - placed;
    times.waiting += now() - helped;

    if (++pictures < 500)
      continue;
    const auto ms = [&](std::atomic<uint32_t> &us) {
      return static_cast<float>(us.exchange(0)) / 1000 / static_cast<float>(pictures);
    };
    const float whole = static_cast<float>(now() - since) / 1000 / static_cast<float>(pictures);
    logger.info(
        "{:.0f} pictures a second, {:.2f} ms each: place {:.2f}, play {:.2f}, wait {:.2f}; "
        "make {:.2f} + {:.2f}, send {:.2f} + {:.2f}; {:.1f} of {} strips, {:.1f} % sent, {} "
        "times asked for a distance, {} points",
        1000 / whole, whole, ms(times.placing), ms(times.playing), ms(times.waiting),
        ms(times.making[0]), ms(times.making[1]), ms(times.sending[0]), ms(times.sending[1]),
        static_cast<float>(times.strips.exchange(0)) / static_cast<float>(pictures),
        renderer.strips(),
        static_cast<float>(times.pixels.exchange(0)) * 100 /
            static_cast<float>(Table::kWidth * Table::kHeight * pictures),
        table.asked() / static_cast<uint32_t>(pictures), table.score());
    pictures = 0;
    since = now();
  }
}
