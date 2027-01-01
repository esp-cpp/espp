#include <doctest/doctest.h>

#include <vector>

#include "../box_example/main/panel.hpp"

namespace {
using panel::Page;
using panel::Panel;

bool tap(Panel &screen, int x, int y) {
  CHECK_FALSE(screen.touch(true, x, y));
  return screen.touch(false, x, y);
}
} // namespace

TEST_CASE("The BOX panel dispatches one action on release and wraps in both directions") {
  Panel screen;
  CHECK_FALSE(tap(screen, 14, 220));
  CHECK(screen.page() == Page::Timing);
  CHECK(tap(screen, 280, 220));
  CHECK_FALSE(screen.touch(false, 280, 220));
  CHECK_FALSE(tap(screen, 46, 220));
  CHECK(screen.page() == Page::Contacts);
  screen.touch(true, 280, 220);
  CHECK_FALSE(screen.held());
  screen.touch(false, 46, 220);
  CHECK_FALSE(screen.held());
  CHECK(screen.page() == Page::Contacts);
  CHECK_FALSE(tap(screen, 280, 220));
  CHECK(screen.held());
  CHECK_FALSE(tap(screen, 280, 220));
  CHECK_FALSE(screen.held());
}

TEST_CASE("The BOX panel swipes start in the plot and reject short or vertical motion") {
  Panel screen;
  screen.touch(true, 240, 120);
  screen.touch(false, 193, 120);
  screen.touch(true, 240, 120);
  screen.touch(false, 100, 160);
  screen.touch(true, 240, 12);
  screen.touch(false, 100, 12);
  CHECK(screen.page() == Page::Contacts);
  screen.touch(true, 240, 120);
  screen.touch(false, 100, 120);
  CHECK(screen.page() == Page::Range);
  screen.touch(true, 100, 120);
  screen.touch(false, 240, 120);
  CHECK(screen.page() == Page::Contacts);
}

TEST_CASE("The BOX panel animation fits the renderer and the idle frame needs no strips") {
  espp::render2d::Renderer renderer(panel::kConfig);
  REQUIRE(renderer.is_valid());
  std::vector<uint16_t> pixels(renderer.strip_pixels());
  for (const auto &page : panel::kPages) {
    Panel screen;
    screen.select(page.id);
    auto draw = [&](bool testing) {
      screen.draw(renderer, {}, testing);
      CHECK(renderer.counts().left_out == 0);
      unsigned changed = 0;
      for (size_t i = 0; i < renderer.strips(); ++i) {
        if (renderer.has_changed(i)) {
          CHECK(renderer.render(i, pixels));
          ++changed;
        }
      }
      return changed;
    };
    if (page.id != Page::Timing) {
      draw(true);
      for (int i = 0; i < 48; ++i) {
        screen.advance(33);
        draw(true);
      }
      CHECK(draw(true) == 0);
    }
    draw(false);
    CHECK(draw(false) == 0);
    tap(screen, 280, 220);
    if (page.id != Page::Timing)
      CHECK(draw(false) > 0);
    screen.advance(1000);
    if (page.id == Page::Contacts || page.id == Page::Timing)
      CHECK(draw(false) == 0);
    else
      CHECK(draw(false) > 0);
  }
}
