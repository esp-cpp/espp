#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <mutex>
#include <string>

#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "esp-box.hpp"
#include "logger.hpp"
#include "task.hpp"

#include "dirty_regions.hpp"
#include "render2d.hpp"
#include "render3d.hpp"
#include "room.hpp"

using namespace std::chrono_literals;
namespace render2d = espp::render2d;
namespace render3d = espp::render3d;

namespace {
constexpr int kWidth = 320, kHeight = 240, kStripHeight = 24;
constexpr size_t kStripPixels = kWidth * kStripHeight;

/// How long the parts of a picture took, added up, us.
struct Times {
  std::atomic<uint32_t> simulating{0}, placing{0}, waiting{0};
  std::array<std::atomic<uint32_t>, 2> making{}, comparing{}, sending{};
  std::atomic<uint32_t> strips{0}; ///< how many were made
  std::atomic<uint32_t> pixels{0}; ///< and sent
};

/// Write in the top left corner how many pictures there are in a second.
void write_speed(render2d::Renderer &renderer, int pictures) {
  const std::string text = std::to_string(pictures) + " FPS";
  constexpr int kSize = 2;
  const render2d::Vector room = render2d::kSmallFont.size_of(text, kSize), at(8, 6);
  renderer.begin();
  // on a dark plate, so that it can be read whatever is behind it
  const espp::collision::Box2<float> plate{.half = room * 0.5f, .radius = 4};
  renderer.draw(plate, render2d::Frame{.origin = at + room * 0.5f}, {.color = 0, .opacity = 0.5f});
  renderer.draw_text(text, at, {}, kSize);
}

uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time()); }

template <typename T> T *internal(size_t count, uint32_t caps = MALLOC_CAP_INTERNAL) {
  return static_cast<T *>(heap_caps_malloc(count * sizeof(T), caps | MALLOC_CAP_8BIT));
}
} // namespace

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Crates", .level = espp::Logger::Verbosity::INFO});

  auto &box = espp::EspBox::get();
  box.set_log_level(espp::Logger::Verbosity::WARN);
  if (!box.initialize_lcd()) {
    logger.error("Could not initialize the display");
    return;
  }
  const bool has_imu = box.initialize_imu();
  if (!has_imu)
    logger.warn("No motion sensor: gravity stays as it is");

  // everything that the pixels go through is in internal memory
  const render3d::Renderer::Config config{.width = kWidth,
                                          .height = kHeight,
                                          .strip_height = kStripHeight,
                                          .max_vertices = 2300,
                                          .max_triangles = 1100,
                                          .max_meshes = 56,
                                          .background = std::nullopt}; // there is a wall everywhere
  const size_t needed = render3d::Renderer::memory_needed(config);
  render3d::Renderer renderer(config, {internal<std::byte>(needed), needed});
  std::array<std::array<uint16_t *, 2>, 2> pixels{};
  std::array<uint16_t *, 2> depths{};
  bool enough = renderer.is_valid();
  for (size_t core = 0; core < 2; core++) {
    for (auto &buffer : pixels[core]) {
      buffer = internal<uint16_t>(kStripPixels, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
      enough = enough && buffer != nullptr;
    }
    depths[core] = internal<uint16_t>(kStripPixels);
    enough = enough && depths[core] != nullptr;
  }
  if (!enough) {
    logger.error("There is not enough internal memory");
    return;
  }

  // what is written over the room, into the same strips
  render2d::Renderer writing({.width = kWidth,
                              .height = kHeight,
                              .strip_height = kStripHeight,
                              .max_things = 2,
                              .max_corners = 4,
                              .max_letters = 16,
                              .background = std::nullopt});

  static crates::Room room;
  std::atomic<uint32_t> finger{0};  // x and y of where one is on the display, or 0
  std::atomic<uint32_t> touched{0}; // and of where it came down, until that is seen to
  std::atomic<bool> pressed{false}; // the button below the display
  std::atomic<bool> boot_pressed{false};
  if (!box.initialize_touch([&](const auto &touch) {
        static bool was_down = false, was_pressed = false;
        const auto at = box.touchpad_convert(touch);
        const bool down = at.num_touch_points > 0;
        const uint32_t place = down ? 0x80000000U | static_cast<uint32_t>(at.x) << 12 | at.y : 0;
        finger = place;
        if (down && !was_down)
          touched = place;
        was_down = down;
        const bool press = at.btn_state != 0;
        if (press && !was_pressed)
          pressed = true;
        was_pressed = press;
      }))
    logger.warn("No touchscreen");
  box.initialize_boot_button([&](const auto &event) {
    if (event.active)
      boot_pressed = true;
  });

  // Each core makes strips and sends them, whichever is next, until there are none left. It has two
  // buffers: while one is on its way to the display it fills the other.
  // Where nothing moves the display already has what it needs. So strips in which nothing has
  // changed are not made, and of the others only the part that has is sent.
  Times times;
  espp::DirtyRegions dirty(
      {.width = kWidth, .height = kHeight, .strip_height = kStripHeight, .swap_bytes = true});
  std::atomic<size_t> next_strip{0};
  std::mutex display;
  std::array<size_t, 2> free_buffer{}; // it goes on to the next picture, as what is on its way does
  const auto make_strips = [&](size_t core) {
    size_t &buffer = free_buffer[core];
    for (size_t strip; (strip = next_strip++) < renderer.strips();) {
      if (!renderer.has_changed(strip) && !writing.has_changed(strip))
        continue;
      times.strips++;
      uint16_t *to = pixels[core][buffer];
      const uint32_t start = now();
      renderer.render(strip, {to, kStripPixels}, {depths[core], kStripPixels});
      writing.render(strip, {to, kStripPixels});
      const uint32_t made = now();
      const auto changed = dirty.take(strip, {to, kStripPixels});
      const uint32_t compared = now();
      times.making[core] += made - start;
      times.comparing[core] += compared - made;
      if (changed.empty())
        continue;
      {
        std::scoped_lock lock(display);
        // (this waits until what was sent before is on the display, and not for this one)
        for (const auto &region : changed)
          box.write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                              region.y + region.height - 1, region.bytes(), 0);
      }
      buffer ^= 1;
      times.sending[core] += now() - compared;
      times.pixels += static_cast<uint32_t>(changed.count());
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

  uint32_t last = now(), since = last, switched = last, light_switched = last;
  espp::Vector3f gravity = room.world().gravity;
  bool has_gravity = true;
  int pictures = 0;
  uint32_t written = last; // when the speed was, and how many pictures there were since
  int pictures_since = 0;
  while (true) {
    // The picture is placed, and the other core begins to make it. Meanwhile this one lets time go
    // on for the next, and then helps with what is left
    const uint32_t start = now();
    room.draw(renderer);
    if (start - written >= 500000) {
      write_speed(writing, static_cast<int>(std::lround(1e6f * static_cast<float>(pictures_since) /
                                                        static_cast<float>(start - written))));
      written = start;
      pictures_since = 0;
    }
    pictures_since++;
    const uint32_t placed = now();
    next_strip = 0;
    xSemaphoreGive(begin);

    if (has_imu) {
      std::error_code ec;
      // in g and against gravity, x to the right, y down and z into the display
      const auto felt = box.imu()->read_accelerometer(ec);
      if (!ec)
        gravity = espp::Vector3f(-felt.x, felt.y, felt.z) * 9.81f;
    }
    // (a button may bounce, so what comes right after a press is a part of it)
    if (pressed.exchange(false) && start - switched > 250000) {
      switched = start;
      has_gravity = !has_gravity;
      if (!has_gravity)
        room.stir(gravity * (-1 / 9.81f));
      logger.info("Gravity is {}", has_gravity ? "on" : "off");
    }
    if (boot_pressed.exchange(false) && start - light_switched > 250000) {
      light_switched = start;
      room.set_light(!room.is_light());
      logger.info("The light is {}", room.is_light() ? "on" : "off");
    }
    room.world().gravity = has_gravity ? gravity : espp::Vector3f();
    // A finger on something takes hold of it, and moves it. One beside them throws a ball
    const uint32_t came_down = touched.exchange(0), at = came_down != 0 ? came_down : finger.load();
    const float x = static_cast<float>((at >> 12) & 0xfff) / (kWidth / 2) - 1,
                y = static_cast<float>(at & 0xfff) / (kHeight / 2) - 1;
    if (at == 0)
      room.release();
    else if (came_down == 0)
      room.drag(x, y);
    else if (!room.grab(x, y))
      room.throw_ball(x, y);
    // as long as the last picture took, in steps that are not too long
    const float seconds = std::min(static_cast<float>(start - last) / 1e6f, 0.05f);
    last = start;
    const int steps = seconds > 0.022f ? 2 : 1;
    for (int i = 0; i < steps; i++)
      room.step(seconds / static_cast<float>(steps));
    const uint32_t simulated = now();
    make_strips(0);
    const uint32_t helped = now();
    xSemaphoreTake(done, portMAX_DELAY);

    times.placing += placed - start;
    times.simulating += simulated - placed;
    times.waiting += now() - helped;
    if (++pictures < 100)
      continue;
    const auto ms = [&](std::atomic<uint32_t> &us) {
      return static_cast<float>(us.exchange(0)) / 1000 / static_cast<float>(pictures);
    };
    const float whole = static_cast<float>(now() - since) / 1000 / static_cast<float>(pictures);
    const auto &counts = room.world().counts();
    logger.info(
        "{:.1f} pictures a second, {:.1f} ms each: place {:.1f}, simulate {:.1f}, wait "
        "{:.1f}; make {:.1f} + {:.1f}, compare {:.1f} + {:.1f}, send {:.1f} + {:.1f}; {:.1f} "
        "of {} strips, {} % sent, {} triangles, {} awake, {} contacts",
        1000 / whole, whole, ms(times.placing), ms(times.simulating), ms(times.waiting),
        ms(times.making[0]), ms(times.making[1]), ms(times.comparing[0]), ms(times.comparing[1]),
        ms(times.sending[0]), ms(times.sending[1]),
        static_cast<float>(times.strips.exchange(0)) / static_cast<float>(pictures),
        renderer.strips(),
        times.pixels.exchange(0) / static_cast<uint32_t>(kWidth * kHeight * pictures / 100),
        renderer.counts().triangles_drawn, counts.awake, counts.contacts);
    pictures = 0;
    since = now();
  }
}
