#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "lcars.hpp"
#include "render2d_canvas.hpp"
#include "render2d_fonts.hpp"

namespace {
using namespace espp::lcars;
using namespace espp::render2d;
enum class Page { Log = 7, Sensor = 13 };
enum class Action { Save };
using Screen = Display<Page, Action>;
constexpr Screen::Page kPages[] = {{Page::Sensor, "SENSOR", "SAVE", Action::Save},
                                   {Page::Log, "LOG"}};

std::vector<uint16_t> draw_pixels(const Screen &screen, const Status &status, bool smooth) {
  const int width = screen.config().width, height = screen.config().height;
  std::vector<uint16_t> pixels(static_cast<std::size_t>(width) * height);
  if (!smooth) {
    screen.draw_frame(
        Raster(Rect{0, 0, width, height},
               [&](int x, int y, int n, uint16_t ink) {
                 std::fill_n(pixels.begin() + static_cast<std::ptrdiff_t>(y) * width + x, n, ink);
               }),
        status);
  } else {
    Renderer renderer({.width = width, .height = height, .strip_height = 8});
    renderer.begin();
    screen.draw_frame(RendererCanvas(renderer), status);
    REQUIRE(renderer.counts().left_out == 0);
    for (size_t i = 0; i < renderer.strips(); ++i)
      REQUIRE(renderer.render(i, std::span(pixels).subspan(i * width * 8, width * 8)));
  }
  return pixels;
}
} // namespace

TEST_CASE("invalid configurations neither dispatch nor draw") {
  constexpr Screen::Page duplicate[] = {kPages[0], kPages[0]};
  for (auto config :
       {Screen::Config{}, Screen::Config{.pages = kPages, .font = {}},
        Screen::Config{.width = 191, .pages = kPages},
        Screen::Config{.height = 127, .pages = kPages},
        Screen::Config{.width = 32768, .pages = kPages},
        Screen::Config{.height = 32768, .pages = kPages}, Screen::Config{.pages = duplicate}}) {
    Screen screen(config);
    CHECK_FALSE(screen.is_valid());
    CHECK_FALSE(screen.select(Page::Sensor));
    CHECK(screen.current() == nullptr);
    CHECK_FALSE(screen.press(Key::Next));
    CHECK_FALSE(screen.tap(220, 220));
    CHECK(screen.layout().body.width == 0);
    screen.draw(Raster(Rect{0, 0, 240, 240}, [](int, int, int, uint16_t) { FAIL("draw"); }), {},
                [](auto &&...) { FAIL("paint"); });
  }
}

TEST_CASE("key and touch navigation share page order, boundaries and activation rules") {
  Screen a({.pages = kPages});
  Screen b({.width = 320, .height = 176, .pages = kPages, .navigation = false});
  REQUIRE(a.is_valid());
  REQUIRE(b.is_valid());
  CHECK(a.current()->id == Page::Sensor);
  CHECK(a.hit_test(0, 205) == Key::Previous);
  CHECK_FALSE(a.hit_test(29, 205));
  CHECK_FALSE(a.tap(32, 239));
  CHECK(a.current()->id == Page::Log);
  CHECK_FALSE(a.press(Key::Activate));
  CHECK(a.layout().action.width == 0);
  CHECK_FALSE(a.select(static_cast<Page>(9)));
  CHECK(a.current()->id == Page::Log);
  a.press(Key::Next);
  CHECK(a.press(Key::Activate) == Action::Save);
  a.press(Key::Previous);
  CHECK(a.current()->id == Page::Log);
  CHECK(a.select(Page::Sensor));
  CHECK_FALSE(b.hit_test(10, 160));
  CHECK(b.tap(319, 175) == Action::Save);
  b.press(Key::Next);
  CHECK(b.current()->id == Page::Log);
  CHECK(a.current()->id == Page::Sensor);
  CHECK(a.tap(175, 205) == Action::Save);
  CHECK_FALSE(a.hit_test(174, 205));
  CHECK_FALSE(a.hit_test(240, 239));
  CHECK_FALSE(a.hit_test(239, 240));
  for (auto visibility : {Visibility::Disabled, Visibility::Hidden}) {
    const Status status{.action = visibility, .pressed = Key::Activate};
    CHECK_FALSE(a.press(Key::Activate, status));
    CHECK_FALSE(a.tap(200, 220, status));
    CHECK((a.layout(status).action.width == 0) == (visibility == Visibility::Hidden));
  }
  Screen one({.pages = std::span(kPages).first(1)});
  CHECK_FALSE(one.hit_test(0, 220));
  one.press(Key::Next);
  CHECK(one.current()->id == Page::Sensor);
}

TEST_CASE("indexed strips agree with the full picture, even with long labels and clipped content") {
  const std::string long_text(4096, 'W');
  const Screen::Page pages[] = {{Page::Sensor, long_text, long_text, Action::Save}, kPages[1]};
  constexpr int width = 192, height = 128;
  Screen screen({.width = width, .height = height, .pages = pages, .theme = {0, 1, 2, 3, 4, 5}});
  const auto picture = [&](int lines, Visibility action) {
    std::vector<uint16_t> image(width * height, 99);
    for (int y = 0; y < height; y += lines) {
      const int rows = std::min(lines, height - y);
      Raster canvas(Rect{0, y, width, rows}, [&](int x, int row, int n, uint16_t ink) {
        if (row < y || row >= y + rows || x < 0 || x + n > width || ink > 6)
          FAIL("invalid run");
        std::fill_n(image.begin() + row * width + x, n, ink);
      });
      screen.draw(canvas, {long_text, long_text, long_text, action, Key::Activate, 4, 7},
                  [](Page page, const auto &surface, Rect, const auto &) {
                    CHECK(page == Page::Sensor);
                    surface.fill({0, 0, width, height}, 6);
                  });
    }
    return image;
  };
  for (auto action : {Visibility::Enabled, Visibility::Disabled, Visibility::Hidden}) {
    const auto full = picture(height, action);
    CHECK(picture(7, action) == full);
    CHECK(picture(1, action) == full);
    CHECK(std::count(full.begin(), full.end(), 6) == (width - 32) * (height - 68));
    CHECK(std::count(full.begin(), full.end(), 99) == 0);
    CHECK(full[110 * width + 131] == (action == Visibility::Hidden     ? 0
                                      : action == Visibility::Disabled ? 4
                                                                       : 5));
  }
}

TEST_CASE("truncated readings and centered badges end in two dots on both canvases") {
  constexpr int height = 240;
  for (int width : {192, 240}) {
    const Screen screen({.width = width, .height = height, .pages = kPages});
    for (bool smooth : {false, true}) {
      CAPTURE(width);
      CAPTURE(smooth);
      const auto picture = [&](const Status &status) {
        return draw_pixels(screen, status, smooth);
      };
      const auto full = picture({.message = "BATTERY LEVEL 100 %"});
      CHECK(full == picture({.message = width == 240 ? "BATTERY LEVEL .." : "BATTER.."}));
      CHECK(full != picture({.message = width == 240 ? "BATTERY LEVEL 10" : "BATTERY "}));
      CHECK(picture({.badge = "1234567890"}) == picture({.badge = "1234567.."}));
      CHECK(picture({.badge = "123456789"}) != picture({.badge = "1234567.."}));
    }
  }
}

TEST_CASE("a proportional face changes labels without moving the controls") {
  Screen standard({.pages = kPages});
  Screen custom({.pages = kPages, .font = kFont16});
  REQUIRE(custom.is_valid());
  for (bool smooth : {false, true}) {
    Status state{.badge = "SCI",
                 .message = "23 \xc2\xb0"
                            "C",
                 .tag = "HOLD"};
    const auto pixels = draw_pixels(custom, state, smooth);
    CHECK(pixels != draw_pixels(standard, state, smooth));
    state.message = "23  C";
    CHECK(pixels != draw_pixels(custom, state, smooth));
    Screen tall({.pages = kPages, .font = kDigits48});
    CHECK(draw_pixels(tall, state, smooth) == draw_pixels(standard, state, smooth));
  }
  for (int x = 0; x < 240; ++x)
    CHECK(custom.hit_test(x, 205) == standard.hit_test(x, 205));
  CHECK(custom.tap(175, 205) == Action::Save);
}

TEST_CASE("a label that is too long is shown whole in a smaller font if that has its letters") {
  const Screen standard({.pages = kPages}), custom({.pages = kPages, .font = kFont16});
  // Only the message differs, as nothing else of the footer has letters but for the arrows.
  const auto footer = [&](const Screen &screen, std::string_view message, bool smooth) {
    const Status state{.message = message, .action = Visibility::Hidden};
    auto pixels = draw_pixels(screen, state, smooth);
    const auto area = screen.layout(state).message;
    for (int y = 0; y < 240; ++y)
      std::fill_n(pixels.begin() + y * 240, y < area.y ? 240 : area.x, uint16_t{0});
    return pixels;
  };
  for (bool smooth : {false, true}) {
    // 20 letters fit in the panel font, and 28 in the small one. Both are as with the default font.
    for (const char *message : {"WARNING: MMMM 87 % M", "WARNING: MMMM 87 % MMMMMMMM"})
      CHECK(footer(custom, message, smooth) == footer(standard, message, smooth));
    // What comes after a line break changes nothing.
    for (const auto *screen : {&standard, &custom})
      CHECK(footer(*screen, "A\nBBBBBB", smooth) ==
            footer(*screen, "A\n" + std::string(100, 'B'), smooth));
  }
}

TEST_CASE("a narrow header keeps both POWER and HOLD") {
  const Screen::Page pages[] = {{Page::Sensor, "POWER"}};
  const Screen panel({.width = 192, .pages = pages});
  const Screen custom({.width = 192, .pages = pages, .font = kFont16});
  for (bool smooth : {false, true}) {
    const auto expected = draw_pixels(panel, {.tag = "HOLD"}, smooth);
    const auto actual = draw_pixels(custom, {.tag = "HOLD"}, smooth);
    CHECK(std::equal(actual.begin(), actual.begin() + 18 * 192, expected.begin()));
  }
}

TEST_CASE("truncation reserves both dots and keeps whole UTF-8 letters") {
  Screen screen({.width = 192, .pages = kPages, .font = kFont16});
  const int width = screen.layout().message.width - 8;
  const std::string micro = "\xc2\xb5";
  REQUIRE(kFont16.letter(0xb5).width > 0);
  std::string prefix;
  while (kFont16.size_of(prefix + micro + "..").x() <= width)
    prefix += micro;
  REQUIRE_FALSE(prefix.empty());
  const auto expected = prefix + "..";
  const auto text = prefix + micro + "WWWW";
  for (bool smooth : {false, true})
    CHECK(draw_pixels(screen, {.message = text}, smooth) ==
          draw_pixels(screen, {.message = expected}, smooth));
}

TEST_CASE("a face without punctuation cannot hide controls or truncation") {
  constexpr uint8_t blank[8]{};
  constexpr Glyph glyphs[] = {{.advance = 8}};
  // These fonts substitute a blank for every symbol, including the arrows and dots.
  const Font fixed{.lines = blank, .width = 8, .height = 8};
  const Font late{.lines = blank, .width = 8, .height = 8, .first = 'A'};
  const Font proportional{.lines = blank, .height = 8, .glyphs = glyphs};
  const Screen standard({.pages = kPages});
  const auto footer = standard.layout().message;
  for (const auto &font : {fixed, late, proportional}) {
    const Screen screen({.pages = kPages, .font = font});
    for (bool smooth : {false, true}) {
      const auto original = draw_pixels(standard, {}, smooth);
      const auto empty = draw_pixels(screen, {}, smooth);
      for (int y = footer.y; y < 240; ++y) {
        const auto first = y * 240;
        CHECK(std::equal(empty.begin() + first, empty.begin() + first + footer.x,
                         original.begin() + first));
      }
      const auto truncated = draw_pixels(screen, {.message = "12345678901234567890"}, smooth);
      CHECK(truncated != empty);
    }
  }
}

TEST_CASE("a tall message clears the rule and a line break cannot spill onto it") {
  std::array<uint8_t, 95 * 28> rows{};
  rows.fill(0xff);
  const Font tall{.lines = rows, .width = 8, .height = 28};
  for (const auto &font : {tall, kFont16, kPanelFont}) {
    const Screen screen({.pages = kPages, .font = font});
    for (bool smooth : {false, true}) {
      const auto blank = draw_pixels(screen, {}, smooth);
      const auto text = draw_pixels(screen, {.message = "A\nBBBBBB"}, smooth);
      CHECK(text == draw_pixels(screen, {.message = "A.."}, smooth));
      CHECK(text != blank);
      CHECK(std::equal(text.end() - 7 * 240, text.end(), blank.end() - 7 * 240));
    }
  }
}

TEST_CASE("changing only the font invalidates the affected strips once") {
  const Screen first({.pages = kPages});
  const Screen second({.pages = kPages, .font = kFont16});
  Renderer renderer({.width = 240, .height = 240, .strip_height = 8});
  const Status state{.badge = "SIM", .message = "3 RETURNS", .tag = "HOLD"};
  std::vector<uint16_t> pixels(240 * 240);
  for (const auto *screen : {&first, &second, &second, &first}) {
    renderer.begin();
    screen->draw_frame(RendererCanvas(renderer), state);
    REQUIRE(renderer.counts().left_out == 0);
    const auto expected = draw_pixels(*screen, state, true);
    const bool same = pixels == expected;
    bool changed = false;
    for (size_t i = 0; i < renderer.strips(); ++i) {
      if (!renderer.has_changed(i))
        continue;
      changed = true;
      REQUIRE(renderer.render(i, std::span(pixels).subspan(i * 240 * 8, 240 * 8)));
    }
    CHECK(changed == !same);
    CHECK(pixels == expected);
  }
}

TEST_CASE("the rail marker starts at 168 pixels tall") {
  for (int height : {167, 168}) {
    Screen screen({.width = 240, .height = height, .pages = kPages});
    auto column = [&](unsigned tick) {
      std::vector<uint16_t> pixels(24 * height);
      screen.draw_frame(Raster(Rect{0, 0, 24, height},
                               [&](int x, int y, int n, uint16_t ink) {
                                 std::fill_n(pixels.begin() + y * 24 + x, n, ink);
                               }),
                        {.tick = tick});
      return pixels;
    };
    CHECK((column(0) != column(1)) == (height >= 168));
  }
}

TEST_CASE("the header and footer share edges and text baselines on both example panels") {
  for (const int width : {240, 320}) {
    const int height = width == 240 ? 240 : 176;
    const Screen screen({.width = width, .height = height, .pages = kPages});
    const Status status{.badge = "LIVE", .message = "READY", .tag = "LOG"};
    const auto area = screen.layout(status);
    const auto &theme = screen.config().theme;
    CHECK(area.title.height == area.badge.height);
    CHECK(area.action.x == area.badge.x);
    for (const bool smooth : {false, true}) {
      CAPTURE(width);
      CAPTURE(smooth);
      const auto pixels = draw_pixels(screen, status, smooth);
      const auto pixel = [&](int x, int y) { return pixels[y * width + x]; };
      const int top = area.message.y;
      // Test the straight edge of each cap, away from the antialiased corners.
      CHECK(pixel(area.badge.x + 1, area.title.height - 1) == theme.accent);
      CHECK(pixel(area.badge.x + 1, area.title.height) == theme.background);
      CHECK(pixel(area.previous.width - 1, top) == theme.header);
      CHECK(pixel(area.next.x, top) == theme.footer);
      CHECK(pixel(area.action.x, top) == theme.accent);
      if (width == 320) {
        // On the wider panel the optional top segment fits even with the LOG tag.
        for (int x = 24; x < area.message.x; ++x)
          CHECK(pixel(x, 12) == pixel(x, top));
      }
      const auto first_ink = [&](int x, int y, int w, uint16_t color) {
        for (int row = y; row < height; ++row)
          for (int col = x; col < x + w; ++col)
            if (pixel(col, row) == color)
              return row;
        return height;
      };
      const int title = first_ink(area.title.width - 88, 0, 48, theme.footer);
      CHECK(title == first_ink(area.badge.x + 10, 0, 40, theme.background));
      CHECK(title == first_ink(area.title.width - 33, 0, 28, theme.background));
      const int message = first_ink(area.message.x, top, 48, theme.footer);
      CHECK(message == first_ink(8, top, 12, theme.background));
      CHECK(message == first_ink(area.next.x + 8, top, 12, theme.background));
      CHECK(message == first_ink(area.action.x + 10, top, 40, theme.background));
      CHECK(message + 14 < height);
    }
  }
}

TEST_CASE("a retained panel erases old controls without touching the content") {
  constexpr int width = 240, height = 240;
  Screen screen({.width = width, .height = height, .pages = kPages, .navigation = false});
  const auto body = screen.layout().body;
  std::vector<uint16_t> pixels(width * height, 11);
  const Raster canvas(Rect{0, 0, width, height}, [&](int x, int y, int n, uint16_t ink) {
    std::fill_n(pixels.begin() + y * width + x, n, ink);
  });
  screen.draw_frame(canvas, {.badge = "SCI", .message = "LOCK", .tag = "HOLD", .tick = 1});
  screen.press(Key::Next);
  screen.draw_frame(canvas);
  const auto retained = pixels;
  std::fill(pixels.begin(), pixels.end(), 11);
  screen.draw(canvas, {}, [](Page, const auto &surface, Rect bounds, const auto &) {
    surface.fill(bounds, 11);
  });
  CHECK(pixels == retained);
  CHECK(std::count(pixels.begin(), pixels.end(), 11) == body.width * body.height);
  CHECK(pixels[0] == screen.config().theme.background);
  CHECK(pixels[32] == screen.config().theme.header);
  CHECK(pixels[35 * width + 5] == screen.config().theme.header);
}

TEST_CASE("the renderer skips unchanged strips and sees changes to button state") {
  Screen screen({.pages = kPages});
  Renderer renderer({.width = 240, .height = 240, .strip_height = 8});
  std::array<uint16_t, 240 * 8> pixels{};
  const auto picture = [&](Status state) {
    renderer.begin();
    screen.draw_frame(RendererCanvas(renderer), state);
    CHECK(renderer.counts().left_out == 0);
    int changed = 0;
    for (size_t i = 0; i < renderer.strips(); ++i)
      if (renderer.has_changed(i)) {
        CHECK(renderer.render(i, pixels));
        ++changed;
      }
    return changed;
  };
  const Status state{.badge = "LIVE", .message = "OK"};
  CHECK(picture(state) > 0);
  CHECK(picture(state) == 0);
  const int changed = picture({.badge = "LIVE", .message = "OK", .pressed = Key::Activate});
  CHECK(changed > 0);
  CHECK(changed <= 5);
}
