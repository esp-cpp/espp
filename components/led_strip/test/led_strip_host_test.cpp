// Host tests of espp::LedStrip: the bytes its write function receives for
// each way of setting colors, brightness and shifting, on a strip with a
// brightness byte (APA102) and on one without (WS2812). From the repository
// root:
//
//   ./run_host_tests.sh led_strip

#include <cstdint>
#include <initializer_list>
#include <limits>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "led_strip.hpp"

using espp::LedStrip;

namespace {

// An LedStrip whose write function records the last frame.
// (Not movable: the write function points at it. The factories below return
// it by prvalue, which constructs it in place.)
struct CaptureStrip {
  std::vector<uint8_t> frame;
  size_t writes = 0;
  LedStrip strip;

  explicit CaptureStrip(size_t num_leds, bool send_brightness,
                        LedStrip::ByteOrder byte_order = LedStrip::ByteOrder::RGB,
                        std::span<const uint8_t> start_frame = {},
                        std::span<const uint8_t> end_frame = {})
      : strip({.num_leds = num_leds,
               .write =
                   [this](const uint8_t *data, size_t length) {
                     frame.assign(data, data + length);
                     writes++;
                   },
               .send_brightness = send_brightness,
               .byte_order = byte_order,
               .start_frame = start_frame,
               .end_frame = end_frame,
               .log_level = espp::Logger::Verbosity::NONE}) {}
  CaptureStrip(const CaptureStrip &) = delete;
  CaptureStrip &operator=(const CaptureStrip &) = delete;

  // the frame show() wrote (counting the writes rather than clearing the
  // frame first, which cppcheck reads as shown() always returning nothing)
  const std::vector<uint8_t> &shown() {
    const size_t before = writes;
    REQUIRE(strip.show());
    REQUIRE(writes == before + 1);
    return frame;
  }
};

// A WS2812-style strip: 3 color bytes per LED, no brightness byte.
CaptureStrip ws2812(size_t num_leds = 3) { return CaptureStrip(num_leds, false); }
// An APA102-style strip: a brightness byte (0b111bbbbb) then 3 color bytes.
CaptureStrip apa102(size_t num_leds = 3) { return CaptureStrip(num_leds, true); }

std::vector<uint8_t> repeat(const std::vector<uint8_t> &pixel, size_t times) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i < times; i++)
    out.insert(out.end(), pixel.begin(), pixel.end());
  return out;
}

} // namespace

TEST_CASE("set_all(Rgb) scales each channel from [0, 1] to [0, 255]") {
  auto s = ws2812();
  REQUIRE(s.strip.set_all(espp::Rgb(1.0f, 0.5f, 0.0f)));
  CHECK(s.shown() == repeat({255, 128, 0}, 3));

  auto a = apa102();
  REQUIRE(a.strip.set_all(espp::Rgb(0.2f, 1.0f, 0.6f)));
  CHECK(a.shown() == repeat({0xFF, 51, 255, 153}, 3));
}

TEST_CASE("set_all(Hsv) sets the color the Hsv converts to") {
  auto s = ws2812();
  REQUIRE(s.strip.set_all(espp::Hsv(120.0f, 1.0f, 1.0f))); // green
  CHECK(s.shown() == repeat({0, 255, 0}, 3));
  REQUIRE(s.strip.set_all(espp::Hsv(240.0f, 1.0f, 0.5f))); // half blue
  CHECK(s.shown() == repeat({0, 0, 128}, 3));
}

TEST_CASE("set_all(Rgb) and set_pixel(Rgb) write the same bytes") {
  for (bool send_brightness : {false, true}) {
    CAPTURE(send_brightness);
    for (float brightness : {1.0f, 0.5f, 0.05f, 0.0f}) {
      CAPTURE(brightness);
      const espp::Rgb color(0.9f, 0.3f, 0.1f);
      CaptureStrip all(3, send_brightness), each(3, send_brightness);
      REQUIRE(all.strip.set_all(color, brightness));
      for (int i = 0; i < 3; i++)
        REQUIRE(each.strip.set_pixel(i, color, brightness));
      CHECK(all.shown() == each.shown());
    }
  }
}

TEST_CASE("the integer overloads take a 0-31 brightness, full by default") {
  // WS2812: full brightness is the color itself
  auto s = ws2812(2);
  REQUIRE(s.strip.set_all(200, 100, 50));
  CHECK(s.shown() == repeat({200, 100, 50}, 2));
  REQUIRE(s.strip.set_pixel(0, 255, 255, 255));
  CHECK(s.shown()[0] == 255);
  REQUIRE(s.strip.set_all(200, 100, 50, LedStrip::MAX_BRIGHTNESS));
  CHECK(s.shown() == repeat({200, 100, 50}, 2));
  // brightness / 31, rounded
  REQUIRE(s.strip.set_all(255, 100, 31, 16));
  CHECK(s.shown() == repeat({132, 52, 16}, 2));
  REQUIRE(s.strip.set_all(255, 255, 255, 0));
  CHECK(s.shown() == repeat({0, 0, 0}, 2));

  // APA102: the brightness byte carries it, the color stays as given
  auto a = apa102(2);
  REQUIRE(a.strip.set_all(200, 100, 50));
  CHECK(a.shown() == repeat({0xFF, 200, 100, 50}, 2));
  REQUIRE(a.strip.set_all(200, 100, 50, 16));
  CHECK(a.shown() == repeat({0xF0, 200, 100, 50}, 2));
  REQUIRE(a.strip.set_pixel(1, 1, 2, 3, 0));
  CHECK(a.shown() == std::vector<uint8_t>{0xF0, 200, 100, 50, 0xE0, 1, 2, 3});
}

TEST_CASE("an integer brightness above 31 is clamped to 31") {
  auto s = ws2812(1);
  for (uint8_t brightness : std::initializer_list<uint8_t>{32, 40, 128, 200, 255}) {
    CAPTURE(brightness);
    REQUIRE(s.strip.set_pixel(0, 255, 100, 10, brightness));
    CHECK(s.shown() == std::vector<uint8_t>{255, 100, 10});
    REQUIRE(s.strip.set_all(255, 100, 10, brightness));
    CHECK(s.shown() == std::vector<uint8_t>{255, 100, 10});
  }
  auto a = apa102(1);
  for (uint8_t brightness : std::initializer_list<uint8_t>{32, 40, 128, 255}) {
    CAPTURE(brightness);
    REQUIRE(a.strip.set_pixel(0, 1, 2, 3, brightness));
    CHECK(a.shown() == std::vector<uint8_t>{0xFF, 1, 2, 3});
  }
}

TEST_CASE("a float brightness scales a WS2812 color at 8-bit precision") {
  auto s = ws2812(1);
  REQUIRE(s.strip.set_pixel(0, espp::Rgb(1.0f, 1.0f, 1.0f), 0.5f));
  CHECK(s.shown() == std::vector<uint8_t>{128, 128, 128});
  REQUIRE(s.strip.set_pixel(0, espp::Rgb(1.0f, 0.5f, 0.0f), 0.05f));
  CHECK(s.shown() == std::vector<uint8_t>{13, 6, 0});
  REQUIRE(s.strip.set_all(espp::Rgb(1.0f, 1.0f, 1.0f), 0.0f));
  CHECK(s.shown() == std::vector<uint8_t>{0, 0, 0});
}

TEST_CASE("a float brightness is the APA102 5-bit brightness, rounded") {
  auto a = apa102(1);
  const espp::Rgb white(1.0f, 1.0f, 1.0f);
  const std::pair<float, uint8_t> cases[] = {
      {1.0f, 31}, {0.5f, 16}, {0.1f, 3}, {0.05f, 2}, {0.0f, 0}};
  for (auto [brightness, expected] : cases) {
    CAPTURE(brightness);
    REQUIRE(a.strip.set_pixel(0, white, brightness));
    CHECK(a.shown() == std::vector<uint8_t>{static_cast<uint8_t>(0xE0 | expected), 255, 255, 255});
  }
}

TEST_CASE("a float brightness or channel outside [0, 1] is clamped, not wrapped") {
  espp::Rgb over;
  over.r = 2.0f;
  over.g = -1.0f;
  over.b = std::numeric_limits<float>::quiet_NaN();
  for (float brightness : {1.5f, 10.0f, 1e9f, std::numeric_limits<float>::infinity()}) {
    CAPTURE(brightness);
    auto s = ws2812(1);
    REQUIRE(s.strip.set_pixel(0, espp::Rgb(1.0f, 0.5f, 0.0f), brightness));
    CHECK(s.shown() == std::vector<uint8_t>{255, 128, 0});
    auto a = apa102(1);
    REQUIRE(a.strip.set_all(espp::Rgb(1.0f, 0.5f, 0.0f), brightness));
    CHECK(a.shown() == std::vector<uint8_t>{0xFF, 255, 128, 0});
  }
  for (float brightness : {-0.5f, -10.0f, -1e9f, std::numeric_limits<float>::quiet_NaN()}) {
    CAPTURE(brightness);
    auto s = ws2812(1);
    REQUIRE(s.strip.set_pixel(0, espp::Rgb(1.0f, 0.5f, 0.0f), brightness));
    CHECK(s.shown() == std::vector<uint8_t>{0, 0, 0});
    auto a = apa102(1);
    REQUIRE(a.strip.set_all(espp::Rgb(1.0f, 0.5f, 0.0f), brightness));
    CHECK(a.shown() == std::vector<uint8_t>{0xE0, 255, 128, 0});
  }
  auto s = ws2812(1);
  REQUIRE(s.strip.set_pixel(0, over));
  CHECK(s.shown() == std::vector<uint8_t>{255, 0, 0});
}

TEST_CASE("the byte order applies to every overload") {
  CaptureStrip grb(1, false, LedStrip::ByteOrder::GRB);
  REQUIRE(grb.strip.set_all(espp::Rgb(1.0f, 0.5f, 0.0f)));
  CHECK(grb.shown() == std::vector<uint8_t>{128, 255, 0});
  REQUIRE(grb.strip.set_pixel(0, 10, 20, 30));
  CHECK(grb.shown() == std::vector<uint8_t>{20, 10, 30});

  CaptureStrip bgr(1, true, LedStrip::ByteOrder::BGR);
  REQUIRE(bgr.strip.set_all(10, 20, 30, 7));
  CHECK(bgr.shown() == std::vector<uint8_t>{0xE7, 30, 20, 10});
}

TEST_CASE("start and end frames surround the pixels and are left alone") {
  CaptureStrip a(2, true, LedStrip::ByteOrder::RGB, LedStrip::APA102_START_FRAME,
                 LedStrip::APA102_END_FRAME);
  REQUIRE(a.strip.set_pixel(0, 1, 2, 3));
  REQUIRE(a.strip.set_pixel(1, 4, 5, 6, 1));
  REQUIRE(a.strip.shift_left(-1));
  CHECK(a.shown() ==
        std::vector<uint8_t>{0, 0, 0, 0, 0xE1, 4, 5, 6, 0xFF, 1, 2, 3, 0xFF, 0xFF, 0xFF, 0xFF});
}

TEST_CASE("pixels outside the strip are refused") {
  auto s = ws2812(3);
  REQUIRE(s.strip.set_all(1, 2, 3));
  CHECK_FALSE(s.strip.set_pixel(-1, 9, 9, 9));
  CHECK_FALSE(s.strip.set_pixel(3, 9, 9, 9));
  CHECK_FALSE(s.strip.set_pixel(std::numeric_limits<int>::min(), 9, 9, 9));
  CHECK_FALSE(s.strip.set_pixel(3, espp::Rgb(1.0f, 1.0f, 1.0f)));
  CHECK(s.shown() == repeat({1, 2, 3}, 3));
}

TEST_CASE("shifting by a negative amount shifts the other way") {
  // (built in place: a CaptureStrip must not be moved, its write function
  // points at it)
  auto mark = [](CaptureStrip &s) {
    for (int i = 0; i < 5; i++)
      REQUIRE(s.strip.set_pixel(i, static_cast<uint8_t>(i), 0, 0));
  };
  // the red byte of each LED
  auto reds = [](const std::vector<uint8_t> &frame) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i < frame.size(); i += 3)
      out.push_back(frame[i]);
    return out;
  };
  {
    auto s = ws2812(5);
    mark(s);
    REQUIRE(s.strip.shift_left(1));
    CHECK(reds(s.shown()) == std::vector<uint8_t>{1, 2, 3, 4, 0});
  }
  {
    auto s = ws2812(5);
    mark(s);
    REQUIRE(s.strip.shift_right(1));
    CHECK(reds(s.shown()) == std::vector<uint8_t>{4, 0, 1, 2, 3});
  }
  {
    auto s = ws2812(5);
    mark(s);
    REQUIRE(s.strip.shift_left(-1));
    CHECK(reds(s.shown()) == std::vector<uint8_t>{4, 0, 1, 2, 3});
  }
  {
    auto s = ws2812(5);
    mark(s);
    REQUIRE(s.strip.shift_right(-2));
    CHECK(reds(s.shown()) == std::vector<uint8_t>{2, 3, 4, 0, 1});
  }
  {
    auto s = ws2812(5);
    mark(s);
    REQUIRE(s.strip.shift_left(-4));
    CHECK(reds(s.shown()) == std::vector<uint8_t>{1, 2, 3, 4, 0});
  }
  {
    auto s = ws2812(5);
    mark(s);
    REQUIRE(s.strip.shift_right(0));
    CHECK(reds(s.shown()) == std::vector<uint8_t>{0, 1, 2, 3, 4});
  }
}

TEST_CASE("a shift of the strip's length or more is refused and changes nothing") {
  auto s = ws2812(5);
  for (int i = 0; i < 5; i++)
    REQUIRE(s.strip.set_pixel(i, static_cast<uint8_t>(i), 0, 0));
  const auto before = s.shown();
  for (int shift :
       {5, -5, 6, -100, std::numeric_limits<int>::max(), std::numeric_limits<int>::min()}) {
    CAPTURE(shift);
    CHECK_FALSE(s.strip.shift_left(shift));
    CHECK_FALSE(s.strip.shift_right(shift));
  }
  CHECK(s.shown() == before);
}

TEST_CASE("an APA102 strip shifts whole pixels, brightness byte included") {
  auto a = apa102(3);
  REQUIRE(a.strip.set_pixel(0, 1, 1, 1, 1));
  REQUIRE(a.strip.set_pixel(1, 2, 2, 2, 2));
  REQUIRE(a.strip.set_pixel(2, 3, 3, 3, 3));
  REQUIRE(a.strip.shift_right(-1));
  CHECK(a.shown() == std::vector<uint8_t>{0xE2, 2, 2, 2, 0xE3, 3, 3, 3, 0xE1, 1, 1, 1});
}

TEST_CASE("a strip with no LEDs, or moved from, refuses everything") {
  CaptureStrip empty(0, false);
  CHECK_FALSE(empty.strip.set_all(1, 2, 3));
  CHECK_FALSE(empty.strip.set_all(espp::Rgb(1.0f, 1.0f, 1.0f)));
  CHECK_FALSE(empty.strip.set_pixel(0, 1, 2, 3));
  CHECK_FALSE(empty.strip.shift_left(1));
  CHECK_FALSE(empty.strip.shift_right(-1));
  CHECK_FALSE(empty.strip.show());

  auto s = ws2812(2);
  REQUIRE(s.strip.set_all(7, 8, 9));
  LedStrip moved(std::move(s.strip));
  CHECK_FALSE(s.strip.set_all(1, 2, 3));
  CHECK_FALSE(s.strip.shift_left(1));
  CHECK_FALSE(s.strip.show());
  CHECK(moved.show());
  CHECK(s.frame == repeat({7, 8, 9}, 2));
}
