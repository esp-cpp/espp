// Tests of dirty_regions: what it says to send is enough for a display to show
// each picture. They run on a computer, and as target_test on a board, which
// may work out the checksums in another way.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <climits>
#include <cstring>
#include <random>
#include <thread>
#include <vector>

#include "dirty_regions.hpp"
#include "swap_bytes.hpp"

using espp::DirtyRegions;
using Region = DirtyRegions::Region;

namespace {
#if defined(ESP_PLATFORM)
constexpr int kRuns = 60, kMostWidth = 200, kMostHeight = 100;
#else
constexpr int kRuns = 800, kMostWidth = 330, kMostHeight = 120;
#endif

uint16_t swapped(uint16_t v) { return static_cast<uint16_t>(v << 8 | v >> 8); }

struct Picture {
  int width, height;
  std::vector<uint16_t> pixels;
  Picture(int w, int h, uint16_t color = 0)
      : width(w)
      , height(h)
      , pixels(static_cast<size_t>(w) * static_cast<size_t>(h), color) {}
  uint16_t &at(int x, int y) {
    return pixels[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)];
  }
  void fill(int x, int y, int w, int h, uint16_t color) {
    for (int line = std::max(y, 0); line < std::min(y + h, height); line++)
      for (int column = std::max(x, 0); column < std::min(x + w, width); column++)
        at(column, line) = color;
  }
  /// the pixels of one strip
  std::span<uint16_t> strip(size_t which, int strip_height) {
    const size_t first = which * static_cast<size_t>(strip_height) * static_cast<size_t>(width),
                 count = static_cast<size_t>(strip_height) * static_cast<size_t>(width);
    return std::span(pixels).subspan(first, std::min(count, pixels.size() - first));
  }
  bool operator==(const Picture &) const = default;
};

std::vector<Region> all_of(const DirtyRegions::Regions &regions) {
  return {regions.begin(), regions.end()};
}
/// Without where the pixels are.
std::vector<Region> places_of(const DirtyRegions::Regions &regions) {
  auto places = all_of(regions);
  for (auto &place : places)
    place.pixels = nullptr;
  return places;
}

/// Sends what has changed to a display, as a program does, and looks at how
/// that is told.
struct Sender {
  DirtyRegions dirty;
  Picture display;
  std::vector<uint16_t> buffer;
  size_t sent{0}, regions{0};

  explicit Sender(const DirtyRegions::Config &config)
      : dirty(config)
      , display(config.width, config.height, 0xdead)
      , buffer(static_cast<size_t>(config.width) *
               static_cast<size_t>(std::min(config.strip_height, config.height))) {}

  void send(Picture &picture) {
    sent = regions = 0;
    const auto &config = dirty.config();
    for (size_t strip = 0; strip < dirty.strips(); strip++) {
      const auto from = picture.strip(strip, config.strip_height);
      std::copy(from.begin(), from.end(), buffer.begin());
      // (the whole buffer also for the last strip, which may have fewer lines)
      const auto changed = dirty.take(strip, buffer);
      REQUIRE(changed.size() <= DirtyRegions::kMostRegions);
      int right = 0;
      std::vector<bool> used(buffer.size());
      for (const auto &region : changed) {
        REQUIRE(region.x >= right); // from the left to the right, and none twice
        right = region.x + region.width;
        REQUIRE(right <= config.width);
        REQUIRE(region.width > 0);
        REQUIRE(region.height > 0);
        REQUIRE(region.y >= static_cast<int>(strip) * config.strip_height);
        REQUIRE(region.y + region.height <=
                std::min(static_cast<int>(strip + 1) * config.strip_height, config.height));
        REQUIRE(region.x % DirtyRegions::kTileWidth == 0);
        const auto begins = static_cast<size_t>(region.pixels - buffer.data());
        REQUIRE(begins % 16 == 0);
        REQUIRE(begins + region.count() <= buffer.size());
        REQUIRE(region.bytes() == reinterpret_cast<const uint8_t *>(region.pixels));
        size_t twice = 0;
        for (size_t i = 0; i < region.count(); i++) {
          twice += used[begins + i] ? 1 : 0;
          used[begins + i] = true;
          const int x = region.x + static_cast<int>(i) % region.width,
                    y = region.y + static_cast<int>(i) / region.width;
          display.at(x, y) = config.swap_bytes ? swapped(region.pixels[i]) : region.pixels[i];
        }
        REQUIRE(twice == 0);
      }
      sent += changed.count();
      regions += changed.size();
    }
  }
};
} // namespace

TEST_CASE("the display shows every picture") {
  std::mt19937 random(20261228);
  const auto up_to = [&](int most) { return static_cast<int>(random() % (most + 1U)); };
  size_t sent = 0, pixels = 0, several = 0, pictures = 0;
  for (int run = 0; run < kRuns; run++) {
    const DirtyRegions::Config config{.width = 1 + up_to(run % 4 == 0 ? 40 : kMostWidth),
                                      .height = 1 + up_to(run % 5 == 0 ? 10 : kMostHeight),
                                      .strip_height = 1 + up_to(run % 3 == 0 ? 7 : 50),
                                      .region_cost = run % 3 == 0 ? 0 : up_to(1500),
                                      .swap_bytes = run % 2 == 0};
    CAPTURE(run);
    CAPTURE(config.width);
    CAPTURE(config.height);
    CAPTURE(config.strip_height);
    CAPTURE(config.region_cost);
    Sender sender(config);
    REQUIRE(sender.dirty.is_valid());
    Picture picture(config.width, config.height);
    for (int step = 0; step < 25; step++) {
      for (int change = up_to(6); change > 0; change--) {
        const bool pixel = up_to(1) == 0;
        picture.fill(up_to(config.width) - 5, up_to(config.height) - 5,
                     pixel ? 1 : up_to(up_to(3) == 0 ? config.width : 30),
                     pixel ? 1 : up_to(up_to(3) == 0 ? config.height : 20),
                     static_cast<uint16_t>(random()));
      }
      sender.send(picture);
      CAPTURE(step);
      REQUIRE(sender.display == picture);
      sent += step > 0 ? sender.sent : 0;
      pixels += step > 0 ? picture.pixels.size() : 0;
      several += sender.regions > sender.dirty.strips() ? 1 : 0;
      pictures++;
      const size_t before = sender.sent;
      sender.send(picture); // the same again
      REQUIRE(sender.sent == 0);
      REQUIRE(before <= picture.pixels.size());
    }
  }
  MESSAGE((100 * sent / pixels) << " % sent, " << several << " of " << pictures
                                << " pictures with more regions than strips");
  CHECK(several > pictures / 20); // (or there is little to see here)
}

TEST_CASE("no more is sent than has to be") {
  Sender sender({.width = 320, .height = 80, .strip_height = 40});
  Picture picture(320, 80);
  sender.send(picture);
  CHECK(sender.sent == picture.pixels.size()); // the first one is all new
  CHECK(sender.regions == 2);

  SUBCASE("one pixel is one tile") {
    picture.at(100, 50) = 1;
    const auto changed = sender.dirty.find(1, picture.strip(1, 40));
    CHECK(places_of(changed) == std::vector<Region>{{.x = 96, .y = 48, .width = 16, .height = 8}});
    CHECK(changed[0].pixels == nullptr);
    CHECK(sender.dirty.find(0, picture.strip(0, 40)).empty());
  }
  SUBCASE("two far from each other are two") {
    picture.fill(16, 8, 16, 16, 1);
    picture.fill(288, 24, 32, 16, 2);
    const auto changed = sender.dirty.find(0, picture.strip(0, 40));
    CHECK(places_of(changed) ==
          std::vector<Region>{{.x = 16, .y = 8, .width = 16, .height = 16},
                              {.x = 288, .y = 24, .width = 32, .height = 16}});
    CHECK(changed.count() == 16 * 16 + 32 * 16);
  }
  SUBCASE("two near each other are one") {
    picture.fill(16, 8, 16, 16, 1);
    picture.fill(64, 8, 16, 16,
                 2); // 32 x 16 between them, less than region_cost
    CHECK(places_of(sender.dirty.find(0, picture.strip(0, 40))) ==
          std::vector<Region>{{.x = 16, .y = 8, .width = 64, .height = 16}});
  }
  SUBCASE("a tall one does not make a flat one beside it tall") {
    picture.fill(0, 32, 320, 8, 1);
    picture.fill(160, 0, 16, 40, 2);
    CHECK(places_of(sender.dirty.find(0, picture.strip(0, 40))) ==
          std::vector<Region>{{.x = 0, .y = 32, .width = 160, .height = 8},
                              {.x = 160, .y = 0, .width = 16, .height = 40},
                              {.x = 176, .y = 32, .width = 144, .height = 8}});
  }
  SUBCASE("whole lines stay where they are") {
    picture.fill(0, 8, 320, 16, 1);
    auto strip = picture.strip(0, 40);
    const auto changed = sender.dirty.take(0, strip);
    CHECK(all_of(changed) ==
          std::vector<Region>{
              {.x = 0, .y = 8, .width = 320, .height = 16, .pixels = strip.data() + 8 * 320}});
  }
}

TEST_CASE("what a region costs decides how many there are") {
  const auto changes = [](int cost) {
    DirtyRegions dirty({.width = 640, .height = 8, .strip_height = 8, .region_cost = cost});
    Picture picture(640, 8);
    dirty.find(0, picture.pixels);
    for (int x = 0; x < 640; x += 32)
      picture.at(x, 0) = 1; // each other tile, with 128 pixels between
    return dirty.find(0, picture.pixels).size();
  };
  CHECK(changes(0) == DirtyRegions::kMostRegions); // (there are 20)
  CHECK(changes(127) == DirtyRegions::kMostRegions);
  CHECK(changes(128) == 1);
  CHECK(changes(INT_MAX) == 1);
  CHECK(changes(-5) == DirtyRegions::kMostRegions);
}

TEST_CASE("more places than there can be regions") {
  // Each other tile of a wide picture, near each other on the left and far
  // apart in the end
  Sender sender({.width = 2048, .height = 16, .strip_height = 16, .region_cost = 0});
  Picture picture(2048, 16);
  sender.send(picture);
  for (int x = 0; x < 2048; x += 32)
    picture.fill(x, (x / 32) % 2 * 8, 1, 1, 1);
  sender.send(picture);
  CHECK(sender.display == picture);
  CHECK(sender.regions == DirtyRegions::kMostRegions);
}

TEST_CASE("a large region and a small one far away stay two") {
  Sender sender({.width = 320, .height = 40, .strip_height = 40});
  Picture picture(320, 40);
  sender.send(picture);
  picture.fill(0, 0, 160, 40, 1);
  picture.fill(272, 0, 48, 40, 2);
  sender.send(picture); // (with the small one in its place there is no room for
                        // the large one)
  CHECK(sender.display == picture);
  CHECK(sender.regions == 2);
  // but there is not always room to have them apart
  picture.fill(0, 0, 128, 40, 3);
  picture.fill(160, 0, 160, 40, 4);
  sender.send(picture);
  CHECK(sender.display == picture);
  CHECK(sender.regions == 1);
}

TEST_CASE("changes do not make up for each other") {
  std::mt19937 random(1);
  // Pairs of single bits of two pixels: a sum that is worked out step by step
  // misses some of them on every picture
  size_t missed = 0;
  const DirtyRegions::Config config{.width = 16, .height = 8, .strip_height = 8};
  DirtyRegions dirty(config);
  Picture picture(16, 8);
  for (int kind = 0; kind < 3; kind++) { // black, white and anything
    std::generate(picture.pixels.begin(), picture.pixels.end(), [&] {
      return static_cast<uint16_t>(kind == 0 ? 0 : kind == 1 ? 0xffff : random() & 0xffff);
    });
    dirty.find(0, picture.pixels);
    for (int x = 0; x < 20; x++) {
      for (int beside = 1; beside < 20; beside++) {
        for (int bits = 0; bits < 256; bits++) {
          const auto a = static_cast<uint16_t>(1U << (bits % 16)),
                     b = static_cast<uint16_t>(1U << (bits / 16));
          for (int turn = 0; turn < 2; turn++) { // there, and back
            picture.pixels[static_cast<size_t>(x)] ^= a;
            picture.pixels[static_cast<size_t>(x + beside)] ^= b;
            missed += dirty.find(0, picture.pixels).empty() ? 1 : 0;
          }
        }
      }
    }
  }
  CHECK(missed == 0);
  // Any two pixels, or pairs of them, the other way round
  for (size_t i = 0; i < picture.pixels.size(); i++)
    picture.pixels[i] = static_cast<uint16_t>(i * 0x0101);
  dirty.find(0, picture.pixels);
  missed = 0;
  for (size_t together = 1; together <= 2; together++) {
    for (size_t a = 0; a < picture.pixels.size(); a += together) {
      for (size_t b = a + together; b < picture.pixels.size(); b += together) {
        const auto pixels = picture.pixels.begin();
        std::swap_ranges(pixels + a, pixels + a + together, pixels + b);
        missed += dirty.find(0, picture.pixels).empty() ? 1 : 0;
      }
    }
  }
  CHECK(missed == 0);
  // Two lines
  Picture lines(16, 8);
  for (int y = 0; y < 8; y++)
    lines.fill(0, y, 16, 1, static_cast<uint16_t>(y * 0x0841));
  dirty.find(0, lines.pixels);
  for (int a = 0; a < 8; a++) {
    for (int b = a + 1; b < 8; b++) {
      std::swap_ranges(&lines.at(0, a), &lines.at(0, a) + 16, &lines.at(0, b));
      CHECK_FALSE(dirty.find(0, lines.pixels).empty());
    }
  }
}

TEST_CASE("it does not matter where the pixels are") {
  std::mt19937 random(7);
  // (with whole tiles alone, one that is cut off at the right, and lines of an
  // odd length)
  for (const int width : {96, 100, 101}) {
    CAPTURE(width);
    const auto stride = static_cast<size_t>(width), count = stride * 30;
    DirtyRegions dirty({.width = width, .height = 30, .strip_height = 30});
    std::vector<uint16_t> picture(count), memory(count + 16);
    std::generate(picture.begin(), picture.end(),
                  [&] { return static_cast<uint16_t>(random() & 0xffff); });
    CHECK_FALSE(dirty.find(0, picture).empty());
    for (size_t offset = 0; offset < 16; offset++) {
      CAPTURE(offset);
      const auto pixels = std::span(memory).subspan(offset, count);
      std::copy(picture.begin(), picture.end(), pixels.begin());
      CHECK(dirty.find(0, pixels).empty());
      // and take() from there
      dirty.forget(90, 0, 10, 30);
      dirty.forget(0, 0, 10, 8);
      const auto changed = dirty.take(0, pixels);
      REQUIRE(changed.size() == 2);
      size_t wrong = 0;
      for (const auto &region : changed)
        for (int y = 0; y < region.height; y++)
          for (int x = 0; x < region.width; x++)
            wrong += region.pixels[y * region.width + x] !=
                             picture[static_cast<size_t>((region.y + y) * width + region.x + x)]
                         ? 1
                         : 0;
      CHECK(wrong == 0);
    }
  }
}

TEST_CASE("what is behind the strip stays as it is") {
  // All of a picture is given for its first strip, in which there is no room to
  // have two regions apart
  DirtyRegions dirty({.width = 320, .height = 80, .strip_height = 40, .region_cost = 0});
  Picture picture(320, 80, 0x1111);
  dirty.find(0, picture.pixels);
  dirty.find(1, picture.strip(1, 40));
  picture.fill(0, 0, 128, 40, 0x2222);
  picture.fill(160, 0, 160, 40, 0x3333);
  CHECK(dirty.take(0, picture.pixels).size() == 1);
  CHECK(dirty.take(1, picture.strip(1, 40)).empty());
}

TEST_CASE("swap_bytes") {
  std::vector<uint16_t> pixels(64);
  size_t wrong = 0;
  for (size_t first = 0; first < 16; first++) {
    for (size_t count = 0; count <= 40; count++) {
      for (size_t i = 0; i < pixels.size(); i++)
        pixels[i] = static_cast<uint16_t>(0x1234 + i * 0x0207);
      const std::vector<uint16_t> before = pixels;
      espp::swap_bytes(std::span(pixels).subspan(first, count));
      for (size_t i = 0; i < pixels.size(); i++)
        wrong += pixels[i] != (i >= first && i < first + count ? swapped(before[i]) : before[i]);
    }
  }
  CHECK(wrong == 0);
}

TEST_CASE("forget") {
  DirtyRegions dirty({.width = 100, .height = 50, .strip_height = 20, .region_cost = 0});
  Picture picture(100, 50, 0x1234);
  const auto changed = [&] {
    std::vector<Region> all;
    for (size_t strip = 0; strip < dirty.strips(); strip++) {
      const auto regions = dirty.find(strip, picture.strip(strip, 20));
      all.insert(all.end(), regions.begin(), regions.end());
    }
    return all;
  };
  const std::vector<Region> everything{{.x = 0, .y = 0, .width = 100, .height = 20},
                                       {.x = 0, .y = 20, .width = 100, .height = 20},
                                       {.x = 0, .y = 40, .width = 100, .height = 10}};
  CHECK(changed() == everything);
  CHECK(changed().empty());
  dirty.forget();
  CHECK(changed() == everything);
  dirty.forget(17, 9, 1, 1);
  CHECK(changed() == std::vector<Region>{{.x = 16, .y = 8, .width = 16, .height = 8}});
  dirty.forget(0, 0, 16, 8); // no more than one tile
  CHECK(changed() == std::vector<Region>{{.x = 0, .y = 0, .width = 16, .height = 8}});
  dirty.forget(95, 35, 100, 8); // (a strip begins with a row of its own)
  CHECK(changed() == std::vector<Region>{{.x = 80, .y = 28, .width = 20, .height = 12},
                                         {.x = 80, .y = 40, .width = 20, .height = 8}});
  dirty.forget(-50, -50, INT_MAX, INT_MAX);
  CHECK(changed() == everything);
  for (const auto &[x, y, w, h] : std::vector<std::array<int, 4>>{{100, 0, 10, 10},
                                                                  {0, 50, 10, 10},
                                                                  {-10, 0, 10, 10},
                                                                  {0, -10, 10, 10},
                                                                  {5, 5, 0, 5},
                                                                  {5, 5, 5, 0},
                                                                  {5, 5, -5, -5},
                                                                  {INT_MIN, INT_MIN, -1, -1},
                                                                  {INT_MAX, INT_MAX, 1, 1}})
    dirty.forget(x, y, w, h);
  CHECK(changed().empty());
}

TEST_CASE("sizes that make no sense") {
  std::vector<uint16_t> pixels(100 * 20);
  for (const auto &config : std::vector<DirtyRegions::Config>{{.width = 0},
                                                              {.width = -16},
                                                              {.width = 2049},
                                                              {.height = 0},
                                                              {.height = 2049},
                                                              {.strip_height = 0},
                                                              {.strip_height = -1}}) {
    DirtyRegions dirty(config);
    CHECK_FALSE(dirty.is_valid());
    CHECK(dirty.strips() == 0);
    CHECK(dirty.find(0, pixels).empty());
    CHECK(dirty.take(0, pixels).empty());
    dirty.forget();
    dirty.forget(0, 0, 10, 10);
  }
  DirtyRegions dirty({.width = 100, .height = 30, .strip_height = 20});
  CHECK(dirty.is_valid());
  CHECK(dirty.strips() == 2);
  CHECK(dirty.find(2, pixels).empty());                        // no such strip
  CHECK(dirty.find(0, std::span(pixels).first(1999)).empty()); // too few pixels
  CHECK(dirty.take(0, std::span(pixels).first(1999)).empty());
  CHECK(dirty.find(0, pixels).count() == 2000); // and they were not remembered
  CHECK(dirty.take(1, std::span(pixels).first(999)).empty());
  CHECK(dirty.take(1, std::span(pixels).first(1000)).count() == 1000);
  // a strip that is higher than the picture is all of it
  DirtyRegions whole({.width = 2048, .height = 1, .strip_height = INT_MAX});
  CHECK(whole.strips() == 1);
  CHECK(whole.config().strip_height == 1);
  std::vector<uint16_t> line(2048);
  CHECK(whole.take(0, line).count() == 2048);
}

TEST_CASE("two threads, each with other strips") {
  const DirtyRegions::Config config{.width = 320, .height = 120, .strip_height = 12};
  DirtyRegions dirty(config);
  Picture picture(320, 120), display(320, 120, 1);
  std::mt19937 random(3);
  for (int step = 0; step < 50; step++) {
    picture.fill(static_cast<int>(random() % 300), static_cast<int>(random() % 100), 20, 20,
                 static_cast<uint16_t>(random()));
    std::atomic<size_t> next{0};
    const auto work = [&] {
      std::vector<uint16_t> buffer(320 * 12);
      for (size_t strip; (strip = next++) < dirty.strips();) {
        const auto from = picture.strip(strip, 12);
        std::copy(from.begin(), from.end(), buffer.begin());
        for (const auto &region : dirty.take(strip, buffer))
          for (int y = 0; y < region.height; y++)
            std::copy_n(region.pixels + y * region.width, region.width,
                        &display.at(region.x, region.y + y));
      }
    };
    std::thread other(work);
    work();
    other.join();
    REQUIRE(display == picture);
  }
}
