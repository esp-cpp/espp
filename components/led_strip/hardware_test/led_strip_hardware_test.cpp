// Hardware tests of espp::LedStrip driving a WS2812-style (GRB) strip through
// an espp::Rmt, wired as set in components/led_strip/hardware_test/Kconfig
// (default: a 5x5 Neopixel BFF on a QtPy ESP32-S3's A3 = GPIO 8). See
// test/hardware/README.md.
// (LedStrip does not depend on the rmt component: requires.txt adds it to the
// app.)
#include <doctest/doctest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

#include <esp_heap_caps.h>

#include "led_strip.hpp"
#include "rmt.hpp"
#include "rmt_encoder.hpp"

using namespace std::chrono_literals;

namespace {

constexpr int kGpio = CONFIG_ESPP_HW_TEST_LED_STRIP_GPIO;
constexpr size_t kNumLeds = CONFIG_ESPP_HW_TEST_LED_STRIP_NUM_LEDS;
constexpr bool kHasStrip = kGpio >= 0;
constexpr size_t kResolutionHz = 10'000'000;
constexpr uint16_t kResetUs = 50;

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

// The time a WS2812 frame takes on the wire: 24 bits of 1.2 us per LED, then
// the reset code.
int64_t frame_us(size_t num_leds) {
  return static_cast<int64_t>(num_leds) * 24 * 12 / 10 + kResetUs;
}

// An RMT encoder for WS2812 frames: the bytes, then the reset code.
std::unique_ptr<espp::RmtEncoder> make_ws2812_encoder() {
  auto state = std::make_shared<int>(0);
  return std::make_unique<espp::RmtEncoder>(espp::RmtEncoder::Config{
      .bytes_encoder_config = espp::RmtEncoder::ws2812_10mhz_bytes_encoder_config,
      .encode = [state](rmt_channel_handle_t channel, rmt_encoder_t *copy_encoder,
                        rmt_encoder_t *bytes_encoder, const void *data, size_t size,
                        rmt_encode_state_t *ret_state) -> size_t {
        static constexpr uint16_t reset_ticks = kResolutionHz / 1'000'000 * kResetUs / 2;
        static const rmt_symbol_word_t reset_code = (rmt_symbol_word_t){
            .duration0 = reset_ticks,
            .level0 = 0,
            .duration1 = reset_ticks,
            .level1 = 0,
        };
        rmt_encode_state_t session_state = RMT_ENCODING_RESET;
        int out_state = RMT_ENCODING_RESET;
        size_t symbols = 0;
        if (*state == 0) {
          symbols += bytes_encoder->encode(bytes_encoder, channel, data, size, &session_state);
          if (session_state & RMT_ENCODING_COMPLETE)
            *state = 1;
          if (session_state & RMT_ENCODING_MEM_FULL) {
            *ret_state = static_cast<rmt_encode_state_t>(out_state | RMT_ENCODING_MEM_FULL);
            return symbols;
          }
        }
        if (*state == 1) {
          symbols += copy_encoder->encode(copy_encoder, channel, &reset_code, sizeof(reset_code),
                                          &session_state);
          if (session_state & RMT_ENCODING_COMPLETE) {
            *state = 0;
            out_state |= RMT_ENCODING_COMPLETE;
          }
          if (session_state & RMT_ENCODING_MEM_FULL)
            out_state |= RMT_ENCODING_MEM_FULL;
        }
        *ret_state = static_cast<rmt_encode_state_t>(out_state);
        return symbols;
      },
      .del = [](rmt_encoder_t *) -> esp_err_t { return ESP_OK; },
      .reset = [state](rmt_encoder_t *) -> esp_err_t {
        *state = 0;
        return ESP_OK;
      },
  });
}

// An LedStrip whose write function transmits through an Rmt, and remembers
// what it sent.
struct Ws2812Strip {
  espp::Rmt rmt;
  int writes{0};
  bool transmit_ok{true};
  std::vector<uint8_t> last_frame;
  espp::LedStrip strip;

  explicit Ws2812Strip(size_t num_leds = kNumLeds, bool use_dma = false)
      : rmt({.gpio_num = kGpio,
             .resolution_hz = kResolutionHz,
             .log_level = espp::Logger::Verbosity::WARN})
      , strip({.num_leds = num_leds,
               .write =
                   [this](const uint8_t *data, size_t length) {
                     writes++;
                     last_frame.assign(data, data + length);
                     transmit_ok = rmt.transmit(data, length) && transmit_ok;
                   },
               .send_brightness = false,
               .byte_order = espp::LedStrip::ByteOrder::GRB,
               .use_dma = use_dma,
               .log_level = espp::Logger::Verbosity::WARN}) {
    rmt.set_encoder(make_ws2812_encoder());
  }

  void off() {
    CHECK(strip.set_all(0, 0, 0, 31));
    CHECK(strip.show());
  }
};

// set_pixel's scaling of a color byte by its 0-31 brightness without a
// brightness byte on the wire: brightness / 31, rounded, so full brightness
// (31) is the color itself
uint8_t scaled(uint8_t c, uint8_t brightness = 31) { return (c * brightness + 15) / 31; }

// An LedStrip (no hardware) whose write function records the last frame.
// Not movable: the write function points at it.
struct CaptureStrip {
  std::vector<uint8_t> frame;
  espp::LedStrip strip;

  CaptureStrip(size_t num_leds, bool send_brightness,
               espp::LedStrip::ByteOrder byte_order = espp::LedStrip::ByteOrder::RGB)
      : strip({.num_leds = num_leds,
               .write = [this](const uint8_t *data,
                               size_t length) { frame.assign(data, data + length); },
               .send_brightness = send_brightness,
               .byte_order = byte_order,
               .log_level = espp::Logger::Verbosity::WARN}) {}
  CaptureStrip(const CaptureStrip &) = delete;
  CaptureStrip &operator=(const CaptureStrip &) = delete;

  // show() and return the frame it wrote, printed as hex
  const std::vector<uint8_t> &shown(const char *what) {
    frame.clear();
    CHECK(strip.show());
    std::printf("  %s:", what);
    for (auto byte : frame)
      std::printf(" %02x", byte);
    std::printf("\n");
    std::fflush(stdout);
    return frame;
  }
};

std::vector<uint8_t> repeat(const std::vector<uint8_t> &pixel, size_t times) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i < times; i++)
    out.insert(out.end(), pixel.begin(), pixel.end());
  return out;
}

void pattern(const char *what) {
  if (CONFIG_ESPP_HW_TEST_LED_STRIP_SHOW_PATTERNS) {
    std::printf("  [look] %s\n", what);
    std::fflush(stdout);
  }
}

void hold(std::chrono::milliseconds how_long = 500ms) {
  if (CONFIG_ESPP_HW_TEST_LED_STRIP_SHOW_PATTERNS)
    std::this_thread::sleep_for(how_long);
}

} // namespace

TEST_CASE("an LedStrip shows pixels on a WS2812 strip, and show() waits for the frame") {
  if (!kHasStrip) {
    MESSAGE("no strip configured (CONFIG_ESPP_HW_TEST_LED_STRIP_GPIO = -1): skipped");
    return;
  }
  Ws2812Strip s;
  CHECK(s.strip.num_leds() == kNumLeds);

  // the first LED dim white, then a rainbow along the rest
  for (size_t i = 1; i < kNumLeds; i++) {
    CHECK(s.strip.set_pixel(i, espp::Hsv(360.0f * i / kNumLeds, 1.0f, 1.0f), 0.1f));
  }
  CHECK(s.strip.set_pixel(0, 10, 20, 30, 31));
  pattern("strip: the first LED dim white, then a rainbow along the rest");
  REQUIRE(s.strip.show()); // warm up
  const auto start = std::chrono::steady_clock::now();
  REQUIRE(s.strip.show());
  const auto took = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - start)
                        .count();
  MESSAGE("show() of " << kNumLeds << " LEDs took " << took << " us; the frame is "
                       << frame_us(kNumLeds) << " us");
  CHECK(took >= frame_us(kNumLeds) * 9 / 10);
  CHECK(s.writes == 2);
  CHECK(s.transmit_ok);

  // the frame on the wire: 3 bytes per LED, in GRB order
  REQUIRE(s.last_frame.size() == kNumLeds * 3);
  CHECK(s.last_frame[0] == scaled(20));
  CHECK(s.last_frame[1] == scaled(10));
  CHECK(s.last_frame[2] == scaled(30));
  hold(1000ms);

  pattern("strip: off");
  s.off();
  CHECK(s.transmit_ok);
}

TEST_CASE("pixels outside the strip are refused and leave the frame as it was") {
  if (!kHasStrip) {
    MESSAGE("no strip configured: skipped");
    return;
  }
  Ws2812Strip s;
  CHECK(s.strip.set_all(0, 0, 0, 31));
  CHECK(s.strip.set_pixel(kNumLeds - 1, 0, 5, 0, 31));
  REQUIRE(s.strip.show());
  const auto frame = s.last_frame;

  CHECK_FALSE(s.strip.set_pixel(-1, 255, 255, 255, 31));
  CHECK_FALSE(s.strip.set_pixel(static_cast<int>(kNumLeds), 255, 255, 255, 31));
  CHECK_FALSE(s.strip.set_pixel(static_cast<int>(kNumLeds) + 100, 255, 255, 255, 31));
  REQUIRE(s.strip.show());
  CHECK(s.last_frame == frame);
  CHECK(s.transmit_ok);
  s.off();
}

TEST_CASE("shift_right moves one lit LED along the whole strip and back to the start") {
  if (!kHasStrip) {
    MESSAGE("no strip configured: skipped");
    return;
  }
  Ws2812Strip s;
  CHECK(s.strip.set_all(0, 0, 0, 31));
  CHECK(s.strip.set_pixel(0, 0, 0, 40, 31));
  REQUIRE(s.strip.show());
  const auto first = s.last_frame;
  pattern("strip: one blue LED runs along the strip");
  for (size_t i = 1; i <= kNumLeds; i++) {
    CHECK(s.strip.shift_right(1));
    REQUIRE(s.strip.show());
    if (i < kNumLeds) {
      // the lit LED is at index i (its blue byte is the third of the three)
      CHECK(s.last_frame[i * 3 + 2] == scaled(40));
    }
    hold(40ms);
  }
  // all the way round
  CHECK(s.last_frame == first);
  CHECK(s.transmit_ok);
  pattern("strip: off");
  s.off();
}

TEST_CASE("frame memory allocated for DMA sends the same frame") {
  if (!kHasStrip) {
    MESSAGE("no strip configured: skipped");
    return;
  }
  std::vector<uint8_t> frames[2];
  for (int dma = 0; dma < 2; dma++) {
    Ws2812Strip s(kNumLeds, dma == 1);
    for (size_t i = 0; i < kNumLeds; i++) {
      CHECK(s.strip.set_pixel(i, static_cast<uint8_t>(i), 0, static_cast<uint8_t>(40 - i), 31));
    }
    REQUIRE(s.strip.show());
    CHECK(s.transmit_ok);
    frames[dma] = s.last_frame;
    s.off();
  }
  CHECK(frames[0] == frames[1]);
}

TEST_CASE("a strip can be created, shown, moved and destroyed repeatedly without leaking") {
  if (!kHasStrip) {
    MESSAGE("no strip configured: skipped");
    return;
  }
  auto cycle = [](bool use_dma) {
    Ws2812Strip s(kNumLeds, use_dma);
    CHECK(s.strip.set_all(0, 0, 0, 31));
    REQUIRE(s.strip.show());
    // a moved-to strip drives the LEDs; the moved-from one has no frame left
    espp::LedStrip moved(std::move(s.strip));
    CHECK(moved.show());
    CHECK_FALSE(s.strip.show());
    CHECK(s.writes == 2);
    CHECK(s.transmit_ok);
  };
  cycle(false); // the first ones may allocate driver state that stays
  cycle(true);
  const size_t before = free_heap();
  for (int i = 0; i < 50; i++) {
    cycle(i % 2 == 1);
  }
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 50 more: " << after << " B");
  CHECK(after + 256 >= before);
}

// The cases below check the bytes LedStrip hands its write function (no
// strip needed), then show the same colors on the strip if there is one.

TEST_CASE("set_all(Rgb) and set_all(Hsv) send each channel scaled to 0-255") {
  CaptureStrip ws(2, false, espp::LedStrip::ByteOrder::GRB);
  CHECK(ws.strip.set_all(espp::Rgb(1.0f, 0.5f, 0.0f)));
  CHECK(ws.shown("WS2812 set_all(Rgb(1, 0.5, 0))") == repeat({128, 255, 0}, 2));
  CHECK(ws.strip.set_all(espp::Hsv(120.0f, 1.0f, 1.0f)));
  CHECK(ws.shown("WS2812 set_all(Hsv(120, 1, 1))") == repeat({255, 0, 0}, 2));

  CaptureStrip apa(2, true);
  CHECK(apa.strip.set_all(espp::Rgb(0.2f, 1.0f, 0.6f)));
  CHECK(apa.shown("APA102 set_all(Rgb(0.2, 1, 0.6))") == repeat({0xff, 51, 255, 153}, 2));

  if (!kHasStrip)
    return;
  Ws2812Strip s;
  CHECK(s.strip.set_all(espp::Hsv(240.0f, 1.0f, 1.0f), 0.05f));
  REQUIRE(s.strip.show());
  pattern("strip: every LED dim blue (set_all(Hsv))");
  hold(1000ms);
  CHECK(s.strip.set_all(espp::Rgb(1.0f, 0.5f, 0.0f), 0.05f));
  REQUIRE(s.strip.show());
  pattern("strip: every LED dim orange (set_all(Rgb))");
  hold(1000ms);
  CHECK(s.transmit_ok);
  pattern("strip: off");
  s.off();
}

TEST_CASE("an integer brightness is 0-31 (default full), clamped above 31") {
  CaptureStrip ws(1, false);
  CHECK(ws.strip.set_all(200, 100, 50));
  CHECK(ws.shown("WS2812 set_all(200, 100, 50)") == std::vector<uint8_t>{200, 100, 50});
  CHECK(ws.strip.set_all(255, 100, 31, 16));
  CHECK(ws.shown("WS2812 set_all(255, 100, 31, 16)") == std::vector<uint8_t>{132, 52, 16});
  CHECK(ws.strip.set_pixel(0, 255, 100, 10, 200));
  CHECK(ws.shown("WS2812 set_pixel(0, 255, 100, 10, 200)") == std::vector<uint8_t>{255, 100, 10});

  CaptureStrip apa(1, true);
  CHECK(apa.strip.set_all(1, 2, 3));
  CHECK(apa.shown("APA102 set_all(1, 2, 3)") == std::vector<uint8_t>{0xff, 1, 2, 3});
  CHECK(apa.strip.set_all(1, 2, 3, 16));
  CHECK(apa.shown("APA102 set_all(1, 2, 3, 16)") == std::vector<uint8_t>{0xf0, 1, 2, 3});
  CHECK(apa.strip.set_pixel(0, 1, 2, 3, 40));
  CHECK(apa.shown("APA102 set_pixel(0, 1, 2, 3, 40)") == std::vector<uint8_t>{0xff, 1, 2, 3});
}

TEST_CASE("a float brightness scales WS2812 colors and is the APA102 5-bit brightness") {
  CaptureStrip ws(1, false);
  CHECK(ws.strip.set_pixel(0, espp::Rgb(1.0f, 1.0f, 1.0f), 0.5f));
  CHECK(ws.shown("WS2812 set_pixel(0, white, 0.5)") == std::vector<uint8_t>{128, 128, 128});
  CHECK(ws.strip.set_pixel(0, espp::Rgb(1.0f, 0.5f, 0.0f), 10.0f));
  CHECK(ws.shown("WS2812 set_pixel(0, Rgb(1, 0.5, 0), 10.0)") == std::vector<uint8_t>{255, 128, 0});
  CHECK(ws.strip.set_pixel(0, espp::Rgb(1.0f, 0.5f, 0.0f), -1.0f));
  CHECK(ws.shown("WS2812 set_pixel(0, Rgb(1, 0.5, 0), -1.0)") == std::vector<uint8_t>{0, 0, 0});

  CaptureStrip apa(1, true);
  CHECK(apa.strip.set_all(espp::Rgb(1.0f, 0.0f, 0.0f), 0.5f));
  CHECK(apa.shown("APA102 set_all(red, 0.5)") == std::vector<uint8_t>{0xf0, 255, 0, 0});
  CHECK(apa.strip.set_all(espp::Rgb(1.0f, 0.0f, 0.0f), 10.0f));
  CHECK(apa.shown("APA102 set_all(red, 10.0)") == std::vector<uint8_t>{0xff, 255, 0, 0});
  CHECK(apa.strip.set_all(espp::Rgb(1.0f, 0.0f, 0.0f), -1.0f));
  CHECK(apa.shown("APA102 set_all(red, -1.0)") == std::vector<uint8_t>{0xe0, 255, 0, 0});
}

TEST_CASE("shifting by a negative amount shifts the other way") {
  CaptureStrip ws(4, false);
  for (int i = 0; i < 4; i++)
    CHECK(ws.strip.set_pixel(i, static_cast<uint8_t>(i + 1), 0, 0));
  CHECK(ws.strip.shift_left(-1)); // = shift_right(1)
  CHECK(ws.shown("shift_left(-1) of reds 1 2 3 4") ==
        std::vector<uint8_t>{4, 0, 0, 1, 0, 0, 2, 0, 0, 3, 0, 0});
  CHECK(ws.strip.shift_right(-2)); // = shift_left(2)
  CHECK(ws.shown("then shift_right(-2)") ==
        std::vector<uint8_t>{2, 0, 0, 3, 0, 0, 4, 0, 0, 1, 0, 0});
  CHECK_FALSE(ws.strip.shift_left(-4)); // a whole strip or more is refused
  CHECK_FALSE(ws.strip.shift_right(4));

  if (!kHasStrip)
    return;
  Ws2812Strip s;
  CHECK(s.strip.set_all(0, 0, 0));
  CHECK(s.strip.set_pixel(0, 0, 40, 0));
  REQUIRE(s.strip.show());
  const auto first = s.last_frame;
  pattern("strip: one green LED runs along the strip, by shift_left(-1)");
  for (size_t i = 1; i <= kNumLeds; i++) {
    CHECK(s.strip.shift_left(-1));
    REQUIRE(s.strip.show());
    if (i < kNumLeds) {
      // the lit LED is at index i (its green byte is the first of the three)
      CHECK(s.last_frame[i * 3] == 40);
    }
    hold(40ms);
  }
  CHECK(s.last_frame == first);
  CHECK(s.transmit_ok);
  pattern("strip: off");
  s.off();
}
