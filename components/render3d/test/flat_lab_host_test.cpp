// Host tests of the 2D half of the Scene Lab's C++ side (../console/flat_lab.hpp), by the functions
// that the page calls. That render2d draws what it is told to is tested where it is.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "art.hpp" // of render2d's example
#include "collision_shapes.hpp"
#include "render2d.hpp"

#include "flat_lab_image.inc"
#include "flat_lab_soft_image.inc"
#include "scene_lab_module.hpp"

namespace {
constexpr int kImage = 0, kBall = 1, kBox = 2, kBar = 3, kText = 4;
constexpr int kSoft = 1000, kAgain = 2000;
using Rgba = std::vector<uint8_t>;

/// A picture that is made of a function, which gives the four bytes of a pixel.
template <typename F> Rgba painted(int width, int height, const F &pixel_at) {
  Rgba rgba;
  for (int y = 0; y < height; y++) {
    for (int x = 0; x < width; x++) {
      const std::array<int, 4> pixel = pixel_at(x, y);
      std::transform(pixel.begin(), pixel.end(), std::back_inserter(rgba),
                     [](int part) { return static_cast<uint8_t>(part); });
    }
  }
  return rgba;
}
/// All of a picture that a renderer makes, as the page has it.
Rgba picture_of(espp::render2d::Renderer &renderer) {
  Rgba rgba;
  std::vector<uint16_t> pixels(renderer.strip_pixels());
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    REQUIRE(renderer.render(strip, pixels));
    const auto count = static_cast<size_t>(renderer.lines(strip) * renderer.config().width);
    for (size_t i = 0; i < count; i++) {
      const int color = pixels[i];
      for (const int part :
           {(color >> 11) * 255 / 31, (color >> 5 & 63) * 255 / 63, (color & 31) * 255 / 31, 255})
        rgba.push_back(static_cast<uint8_t>(part));
    }
  }
  return rgba;
}
Rgba picture(int width = 320, int height = 240) {
  return {sl_flat_rgba(), sl_flat_rgba() + 4 * width * height};
}
std::array<int, 3> pixel(int x, int y, int width = 320) {
  const uint8_t *at = sl_flat_rgba() + 4 * (y * width + x);
  return {at[0], at[1], at[2]};
}
/// An empty scene, on a display of 320 x 240, seen as it is at first.
void begin() {
  REQUIRE(sl_flat_display(320, 240) == 1);
  sl_flat_reset(0);
  sl_flat_ground(0);
  sl_flat_view(0, 0, 0, 1, 0);
}
bool sample(int how, const char *name = "rocket.png") {
  return sl_flat_image(name, 15, 24, sl_flat_sample(), how) == 1;
}
/// How a thing is changed.
struct Look {
  float x{0}, y{0}, angle{0};
  std::array<float, 3> size{};
  float opacity{1};
  int color{0xffff}, flips{0};
};
bool change(int id, const Look &look) {
  const std::array<float, 7> values{look.x,       look.y,       look.angle,  look.size[0],
                                    look.size[1], look.size[2], look.opacity};
  return sl_flat_change(id, values.data(), look.color, look.flips) == 1;
}
double sent(const Said &said) {
  double pixels = 0;
  for (size_t i = 0; i < said.count("sent"); i++) {
    const std::string at = "sent." + std::to_string(i) + ".";
    pixels += said.number(at + "2") * said.number(at + "3");
  }
  return pixels;
}
/// The colors that there are in the picture.
std::set<std::array<int, 3>> colors() {
  std::set<std::array<int, 3>> found;
  for (int y = 0; y < 240; y++) {
    for (int x = 0; x < 320; x++)
      found.insert(pixel(x, y));
  }
  return found;
}
constexpr std::array<int, 3> kBackground{32, 36, 49}; // (as it is with 5 and 6 bits)

/// The programs that the page shows, as they are: they are compiled here.
Rgba as_the_program_draws() {
#include "flat_lab_program.inc"
  CHECK(renderer.counts().left_out == 0);
  return picture_of(renderer);
}
Rgba as_the_program_of_a_view_draws() {
#include "flat_lab_program_of_a_view.inc"
  CHECK(renderer.counts().left_out == 0);
  return picture_of(renderer);
}
} // namespace

TEST_CASE("an image keeps its colors where there are enough of them") {
  begin();
  // 14 colors, half of the pixels not there
  const auto rgba = painted(20, 10, [](int x, int y) {
    const int n = (x * 3 + y) % 14;
    return std::array{(n * 2 + 1) * 8, 255 - n * 16, n * 8, x % 2 == 0 ? 255 : 0};
  });
  for (const int how : {0, 256, 16, kSoft + 256}) {
    CAPTURE(how);
    begin();
    REQUIRE(sl_flat_image("some thing-2.final.png", 20, 10, rgba.data(), how) == 1);
    const Said said(sl_flat_tell_image());
    CHECK(said.text("name") == "kSomeThing2Final");
    CHECK(said.number("width") == 20);
    CHECK(said.number("height") == 10);
    const double opacities = how == 0 ? 0 : 1;
    CHECK(said.number("bytes") == (how == 0    ? 400
                                   : how == 16 ? 100 + 32 + opacities
                                               : 200 + 512 + opacities));
    REQUIRE(sl_flat_add(kImage, 50, 50) >= 0);
    const Said things(sl_flat_things());
    CHECK(things.number("0.size.0") == 2); // a small one is made larger
    REQUIRE(change(static_cast<int>(things.number("0.id")), {.x = 50, .y = 50, .size = {1}}));
    sl_flat_draw();
    for (int y = 0; y < 10; y++) {
      for (int x = 0; x < 20; x++) {
        const uint8_t *from = &rgba[static_cast<size_t>(4 * (y * 20 + x))];
        const std::array<int, 3> color{(from[0] >> 3) * 255 / 31, (from[1] >> 2) * 255 / 63,
                                       (from[2] >> 3) * 255 / 31};
        REQUIRE(pixel(40 + x, 45 + y) == (from[3] == 0 ? kBackground : color));
      }
    }
  }
}

TEST_CASE("the color that stands for what is not there") {
  // where it is in an image itself there is another one that looks the same
  begin();
  const Rgba rgba{255, 0, 255, 255, 1, 2, 3, 0, 255, 0, 255, 127, 255, 0, 255, 128};
  REQUIRE(sl_flat_image("a.png", 4, 1, rgba.data(), 0) == 1);
  const int id = sl_flat_add(kImage, 0, 0);
  REQUIRE(change(id, {.x = 100, .y = 100.5f, .size = {1}}));
  sl_flat_draw();
  CHECK(pixel(98, 100) == std::array{255, 4, 255});
  CHECK(pixel(99, 100) == kBackground);
  CHECK(pixel(100, 100) == kBackground); // (less than a half)
  CHECK(pixel(101, 100) == std::array{255, 4, 255});
}

TEST_CASE("fewer colors than there are") {
  // a round thing with a soft edge, of many colors
  const auto rgba = painted(64, 64, [](int x, int y) {
    const double away = std::hypot(x - 31.5, y - 31.5);
    return std::array{x * 4, y * 4, 255 - x * 2 - y * 2,
                      static_cast<int>(std::clamp((32 - away) * 32, 0.0, 255.0))};
  });
  std::map<int, double> errors;
  for (const int how : {0, 256, 16, kSoft + 256, kSoft + 16}) {
    CAPTURE(how);
    begin();
    REQUIRE(sl_flat_image("round.png", 64, 64, rgba.data(), how) == 1);
    const int id = sl_flat_add(kImage, 100, 100);
    REQUIRE(change(id, {.x = 100, .y = 100, .size = {1}}));
    sl_flat_draw();
    double sum = 0;
    for (int y = 0; y < 64; y++) {
      for (int x = 0; x < 64; x++) {
        const uint8_t *from = &rgba[static_cast<size_t>(4 * (y * 64 + x))];
        const auto now = pixel(68 + x, 68 + y);
        for (size_t c = 0; c < 3; c++) {
          const double wanted = kBackground[c] + (from[c] - kBackground[c]) * from[3] / 255.0;
          sum += (now[c] - wanted) * (now[c] - wanted);
        }
      }
    }
    errors[how] = std::sqrt(sum / (64 * 64 * 3));
  }
  // without soft edges it is mostly those that are not right
  CHECK(errors[0] < 21);
  CHECK(errors[256] < 21);
  CHECK(errors[16] < 23);
  CHECK(errors[kSoft + 256] < 5.6); // (5.36: with steps half as many it is 6.5)
  CHECK(errors[kSoft + 16] < 20);
}

TEST_CASE("images of any size") {
  begin();
  const Rgba one{10, 20, 30, 255};
  CHECK(sl_flat_image("", 0, 1, one.data(), 0) == 0);
  CHECK(sl_flat_image("", 1, -1, one.data(), 0) == 0);
  CHECK(sl_flat_image("", 1, 1, one.data(), 16) == 1);
  CHECK(Said(sl_flat_tell_image()).text("name") == "kImage"); // nothing else is to be had
  CHECK(Said(sl_flat_tell_image()).number("bytes") == 1 + 32);
  // of more pixels than there are different numbers of 16 bits: few colors stay as they are, and
  // many of them get near
  const auto few = painted(1024, 1024, [](int x, int y) {
    return std::array{x < 1000 ? 255 : 0, (x + y) % 2 * 255, 0, 255};
  });
  REQUIRE(sl_flat_image("few.png", 1024, 1024, few.data(), 16) == 1);
  CHECK(sl_flat_image("few.png", 1025, 1, few.data(), 16) == 0);
  const int id = sl_flat_add(kImage, 0, 0);
  REQUIRE(change(id, {.x = -400, .y = 0, .size = {1}}));
  sl_flat_draw();
  CHECK((colors() == std::set<std::array<int, 3>>{
                         {255, 255, 0}, {255, 0, 0}, {0, 255, 0}, {0, 0, 0}, kBackground}));
  // one pixel of another color is not forgotten, among a million
  const auto rare = painted(1024, 1024, [](int x, int y) {
    return x == 500 && y == 100 ? std::array{255, 0, 0, 255} : std::array{0, 0, 255, 255};
  });
  REQUIRE(sl_flat_image("rare.png", 1024, 1024, rare.data(), 16 + kAgain) == 1);
  sl_flat_draw();
  CHECK(
      (colors() == std::set<std::array<int, 3>>{{0, 0, 255}, kBackground})); // (it is not in view)
  REQUIRE(change(id, {.x = 112, .y = 512, .size = {1}}));
  sl_flat_draw();
  CHECK(pixel(100, 100) == std::array{255, 0, 0});
  CHECK(pixel(101, 100) == std::array{0, 0, 255});
  // and the color of most of them stays as it is, however many others there are near it
  const auto sky = painted(512, 512, [](int x, int y) {
    const int n = y * 512 + x;
    return n < 3 * 65536 + 1 ? std::array{80, 120, 160, 255}
                             : std::array{80 + n % 13 * 8, 120 + n % 11 * 8, 160 + n % 7 * 8, 255};
  });
  REQUIRE(sl_flat_image("sky.png", 512, 512, sky.data(), 16 + kAgain) == 1);
  REQUIRE(change(id, {.x = 256, .y = 256, .size = {1}}));
  sl_flat_draw();
  CHECK(pixel(100, 100) == std::array{80 / 8 * 255 / 31, 120 / 4 * 255 / 63, 160 / 8 * 255 / 31});
  const auto many = painted(512, 512, [](int x, int y) {
    return std::array{x / 2, y / 2, (x * 7 + y * 13) % 256, 255};
  });
  REQUIRE(sl_flat_image("many.png", 512, 512, many.data(), 256) == 1);
  const Said said(sl_flat_tell_image());
  CHECK(said.number("bytes") == 512 * 512 + 512);
}

TEST_CASE("an image that is half transparent all over has all colors for that") {
  // a pane of glass, with a color that changes from one side to the other
  for (const int opacity : {60, 128, 230}) {
    CAPTURE(opacity);
    const auto rgba = painted(64, 64, [&](int x, int y) {
      return std::array{x * 4, y * 4, 255 - x * 2 - y * 2, opacity};
    });
    for (const int how : {kSoft + 16, kSoft + 256}) {
      CAPTURE(how);
      begin();
      REQUIRE(sl_flat_image("glass.png", 64, 64, rgba.data(), how) == 1);
      const int id = sl_flat_add(kImage, 100, 100);
      REQUIRE(change(id, {.x = 100, .y = 100, .size = {1}}));
      sl_flat_draw();
      double sum = 0;
      std::set<std::array<int, 3>> found;
      for (int y = 0; y < 64; y++) {
        for (int x = 0; x < 64; x++) {
          const uint8_t *from = &rgba[static_cast<size_t>(4 * (y * 64 + x))];
          const auto now = pixel(68 + x, 68 + y);
          found.insert(now);
          for (size_t c = 0; c < 3; c++) {
            const double wanted = kBackground[c] + (from[c] - kBackground[c]) * from[3] / 255.0;
            sum += (now[c] - wanted) * (now[c] - wanted);
          }
        }
      }
      CHECK(std::sqrt(sum / (64 * 64 * 3)) < (how == kSoft + 16 ? 22.0 : 6.0));
      const size_t least = how == kSoft + 16 ? 12U : opacity == 60 ? 40U : 100U;
      CHECK(found.size() >= least);
    }
  }
  // and what the opaque pixels have no use for, as in a sign of one color with a wide shadow
  const auto sign = painted(64, 64, [](int x, int y) {
    return y < 32 ? std::array{255, 255, 255, 255} : std::array{x * 4, 0, 255 - x * 4, 128};
  });
  begin();
  REQUIRE(sl_flat_image("sign.png", 64, 64, sign.data(), kSoft + 16) == 1);
  REQUIRE(change(sl_flat_add(kImage, 100, 100), {.x = 100, .y = 100, .size = {1}}));
  sl_flat_draw();
  CHECK(colors().size() == 1 + 16); // (with the background)
  // or those of one opacity, for those of another one
  for (const int first : {85, 170}) {
    const auto two = painted(64, 64, [&](int x, int y) {
      return y < 32 ? std::array{0, 255, 0, first} : std::array{x * 4, 0, 255 - x * 4, 255 - first};
    });
    begin();
    REQUIRE(sl_flat_image("two.png", 64, 64, two.data(), kSoft + 16) == 1);
    REQUIRE(change(sl_flat_add(kImage, 100, 100), {.x = 100, .y = 100, .size = {1}}));
    sl_flat_draw();
    CHECK(colors().size() >= 1 + 14);
  }
  // also where one has a few more than its share at first, and the other one a lot
  for (const int first : {85, 170}) {
    const auto two = painted(64, 64, [&](int x, int y) {
      return y < 32 ? std::array{0, 255 - x / 22 * 80, 0, first}
                    : std::array{x * 4, 0, 255 - x * 4, 255 - first};
    });
    begin();
    REQUIRE(sl_flat_image("two.png", 64, 64, two.data(), kSoft + 16) == 1);
    REQUIRE(change(sl_flat_add(kImage, 100, 100), {.x = 100, .y = 100, .size = {1}}));
    sl_flat_draw();
    CHECK(colors().size() >= 1 + 15);
  }
}

TEST_CASE("the opaque colors get all that the others do not need") {
  // fourteen of them, and one color each that is a third and two thirds there: that is sixteen, so
  // none is lost
  const auto rgba = painted(64, 64, [](int x, int) {
    const int n = x / 4;
    return n == 14   ? std::array{0, 255, 0, 85}
           : n == 15 ? std::array{255, 0, 255, 170}
                     : std::array{n * 16 + 8, 255 - n * 16, 0, 255};
  });
  begin();
  REQUIRE(sl_flat_image("some.png", 64, 64, rgba.data(), kSoft + 16) == 1);
  REQUIRE(change(sl_flat_add(kImage, 100, 100), {.x = 100, .y = 100, .size = {1}}));
  sl_flat_draw();
  CHECK(colors().size() == 1 + 16);
  for (int n = 0; n < 14; n++)
    CHECK(pixel(68 + 4 * n + 1, 80) ==
          std::array{(n * 16 + 8) / 8 * 255 / 31, (255 - n * 16) / 4 * 255 / 63, 0});
}

TEST_CASE("the image that is there gets other colors, and another one does not touch it") {
  begin();
  REQUIRE(sample(0));
  const int first = sl_flat_add(kImage, 60, 60);
  sl_flat_draw();
  const auto before = picture();
  // the same one with a color less for each
  auto gray = Rgba(sl_flat_sample(), sl_flat_sample() + 15 * 24 * 4);
  for (size_t i = 0; i < gray.size(); i += 4)
    gray[i] = gray[i + 1] = gray[i + 2] = 128;
  REQUIRE(sl_flat_image("rocket.png", 15, 24, gray.data(), kAgain) == 1);
  CHECK(sent(Said(sl_flat_draw())) > 300); // it is another picture, though it is as large
  CHECK((picture() != before));
  REQUIRE(sample(kAgain));
  sl_flat_draw();
  CHECK((picture() == before));
  // also if it was changed twice since it was drawn, so that its pixels are where they were
  REQUIRE(sample(kAgain));
  REQUIRE(sl_flat_image("rocket.png", 15, 24, gray.data(), kAgain) == 1);
  CHECK(sent(Said(sl_flat_draw())) > 300);
  CHECK((picture() != before));
  REQUIRE(sample(kAgain));
  sl_flat_draw();
  CHECK((picture() == before));
  // another one with the same name
  REQUIRE(sl_flat_image("rocket.png", 15, 24, gray.data(), 16) == 1);
  CHECK(sent(Said(sl_flat_draw())) == 0);
  const int second = sl_flat_add(kImage, 200, 60);
  sl_flat_draw();
  CHECK((picture() != before));
  const Said things(sl_flat_things());
  CHECK(things.text("0.name") == "kRocket");
  CHECK(things.text("1.name") == "kRocket_2");
  REQUIRE(sl_flat_image("rocket.png", 15, 24, gray.data(), 16 + kAgain) == 1);
  CHECK(Said(sl_flat_things()).text("1.name") == "kRocket_2");
  // what they take: each of them once
  const double both = Said(sl_flat_draw()).number("image_bytes");
  CHECK(both == 15 * 24 * 2 + 15 * 24 / 2 + 32 + 1);
  sl_flat_add(kImage, 10, 200);
  CHECK(Said(sl_flat_draw()).number("image_bytes") == both);
  sl_flat_ground(1); // four tiles, and 20 x 15 numbers
  CHECK(Said(sl_flat_draw()).number("image_bytes") == both + 4 * 16 * 16 * 2 + 20 * 15);
  // the header for all of them has each of them once, and that for one has the last one
  const std::string all = sl_flat_images_header(), last = sl_flat_image_header();
  const auto times = [](const std::string &text, const std::string &what) {
    size_t count = 0;
    for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1))
      count++;
    return count;
  };
  CHECK(times(all, "render2d::Image kRocket{") == 1);
  CHECK(times(all, "render2d::Image kRocket_2{") == 1);
  CHECK(times(all, "#pragma once") == 1);
  CHECK(times(last, "render2d::Image ") == 1);
  CHECK(times(last, "render2d::Image kRocket_2{") == 1);
  // one that is there already is that one again, and not another one with the same name
  sl_flat_ground(0);
  REQUIRE(sample(0));
  CHECK(Said(sl_flat_tell_image()).text("name") == "kRocket");
  sl_flat_add(kImage, 30, 30);
  CHECK(Said(sl_flat_draw()).number("image_bytes") == both);
  REQUIRE(sl_flat_image("rocket.png", 15, 24, gray.data(), 16) == 1);
  CHECK(Said(sl_flat_tell_image()).text("name") == "kRocket_2");
  CHECK(std::string(sl_flat_images_header()) == all);
  // so it changes all that is made of it
  REQUIRE(sample(0));
  REQUIRE(sl_flat_image("rocket.png", 15, 24, gray.data(), 256 + kAgain) == 1);
  CHECK(times(sl_flat_images_header(), "kRocketIndices{") == 1);
  // the names of the arrays in such a header are taken as well
  REQUIRE(sl_flat_image("rocket indices.png", 15, 24, sl_flat_sample(), 0) == 1);
  CHECK(Said(sl_flat_tell_image()).text("name") == "kRocketIndices_2");
  // and so is that of render2d's own font, which a program has as well
  REQUIRE(sl_flat_image("small-font.png", 15, 24, sl_flat_sample(), 0) == 1);
  CHECK(Said(sl_flat_tell_image()).text("name") == "kSmallFont_2");
  sl_flat_remove(second);
  sl_flat_remove(first);
  sl_flat_reset(0);
  CHECK(times(sl_flat_images_header(), "render2d::Image ") == 0);
}

TEST_CASE("a header with an image") {
  begin();
  REQUIRE(sample(16));
  CHECK(std::string(sl_flat_image_header()) == program_in("flat_lab_image.inc"));
  // and one with a soft edge
  const auto soft = painted(5, 3, [](int x, int y) {
    return std::array{200, 40 * x, 80 * y, x == 0 ? 0 : x == 1 ? 128 : 255};
  });
  REQUIRE(sl_flat_image("soft spot.webp", 5, 3, soft.data(), kSoft + 16) == 1);
  CHECK(std::string(sl_flat_image_header()) == program_in("flat_lab_soft_image.inc"));
  // it is compiled into this test, and is the same image
  for (const auto *image : {&kRocket, &kSoftSpot}) {
    const bool rocket = image == &kRocket;
    if (rocket)
      REQUIRE(sample(16));
    else
      REQUIRE(sl_flat_image("soft spot.webp", 5, 3, soft.data(), kSoft + 16) == 1);
    begin();
    const int id = sl_flat_add(kImage, 100, 100);
    REQUIRE(change(id, {.x = 100, .y = 100, .size = {3}}));
    sl_flat_draw();
    espp::render2d::Renderer renderer(
        {.width = 320, .height = 240, .background = espp::render2d::rgb565(32, 36, 48)});
    renderer.begin();
    renderer.draw(*image, espp::render2d::frame_at(espp::render2d::Vector(100, 100)), {.scale = 3});
    CHECK((picture_of(renderer) == picture()));
  }
  // and one without a palette says which color is not there
  REQUIRE(sample(0));
  const std::string text = sl_flat_image_header();
  CHECK(text.find(".transparent = 63519,") != std::string::npos);
  CHECK(text.find("std::array<uint16_t, 360> kRocketPixels{") != std::string::npos);
}

TEST_CASE("the program draws the same picture") {
  begin();
  REQUIRE(sample(16));
  sl_flat_reset(1);
  sl_flat_ground(1);
  const int text = sl_flat_add(kText, 20, 20);
  CHECK(sl_flat_write(text, "\"\\ two\nlines", 12) == 1);
  REQUIRE(change(text, {.x = 20.25f, .y = 20, .size = {1}, .opacity = 0.5f, .color = 0xffe0}));
  const Said said(sl_flat_draw());
  CHECK(said.number("drawn") == 6); // (the ground is none of them)
  CHECK(said.number("left_out") == 0);
  CHECK(said.number("renderer_bytes") == 112 * 8 + 8 * 16 + 32 + 6 * 16);
  CHECK(said.number("strip_bytes") == 320 * 40 * 4);
  CHECK(std::string(sl_flat_program()) == program_in("flat_lab_program.inc"));
  CHECK((as_the_program_draws() == picture()));

  // seen from elsewhere, without the ground
  begin();
  const int image = sl_flat_add(kImage, 0, 0), box = sl_flat_add(kBox, 0, 0);
  REQUIRE(change(image, {.x = 10, .y = -20, .angle = 0.25f, .size = {1.5f}, .flips = 3}));
  REQUIRE(change(box, {.x = -30, .y = 5, .size = {20, 10, 10}, .opacity = 0.75f}));
  sl_flat_view(1, 5, -10, 2.5f, 0.3f);
  sl_flat_draw();
  CHECK(std::string(sl_flat_program()) == program_in("flat_lab_program_of_a_view.inc"));
  CHECK((as_the_program_of_a_view_draws() == picture()));
  // it has room for all that there is: ten boxes have forty corners
  begin();
  for (int i = 0; i < 10; i++)
    sl_flat_add(kBox, float(20 * i), 50);
  CHECK(std::string(sl_flat_program()).find(".max_corners = 48,") != std::string::npos);
  // one that is only moved is told as well
  sl_flat_view(1, 5, -10, 1, 0);
  CHECK(std::string(sl_flat_program()).find(".at = Vector(5.0f, -10.0f)") != std::string::npos);
}

TEST_CASE("things are put in, changed, moved and taken out") {
  begin();
  CHECK(sl_flat_add(5, 0, 0) == -1);
  CHECK(sl_flat_add(-1, 0, 0) == -1);
  const int ball = sl_flat_add(kBall, 100, 100), box = sl_flat_add(kBox, 100, 100);
  REQUIRE(ball >= 0);
  REQUIRE(box > ball);
  REQUIRE(change(ball, {.x = 100, .y = 100, .size = {20}, .color = 0xf800}));
  REQUIRE(change(box, {.x = 100, .y = 100, .size = {10, 10, 0}, .color = 0x001f}));
  sl_flat_draw();
  CHECK(pixel(100, 100) == std::array{0, 0, 255});
  CHECK(pixel(100, 115) == std::array{255, 0, 0});
  CHECK(sl_flat_move(ball, 1) == 1); // before the box
  sl_flat_draw();
  CHECK(pixel(100, 100) == std::array{255, 0, 0});
  CHECK(sl_flat_move(ball, 0) == 1); // and behind it
  sl_flat_draw();
  CHECK(pixel(100, 100) == std::array{0, 0, 255});
  CHECK(sl_flat_move(99999, 1) == 0);
  // the others stay in their order
  const int third = sl_flat_add(kBar, 200, 100);
  const auto order = [] {
    const Said said(sl_flat_things());
    return said.text("0.kind") + " " + said.text("1.kind") + " " + said.text("2.kind");
  };
  CHECK(order() == "ball box bar");
  sl_flat_move(ball, 1);
  CHECK(order() == "box bar ball");
  sl_flat_move(ball, 0);
  CHECK(order() == "ball box bar");
  // a bar is no thicker than it is long
  REQUIRE(change(third, {.x = 200, .y = 100, .size = {10, 50}}));
  CHECK(Said(sl_flat_things()).number("2.size.1") == 10);
  sl_flat_remove(third);

  // sizes that make no sense become some that do, and what is no number stays as it was
  REQUIRE(change(box, {.x = NAN, .y = 1e9f, .angle = INFINITY, .size = {NAN, 0, 1000}}));
  const Said said(sl_flat_things());
  CHECK(said.number("1.at.0") == 100);
  CHECK(said.number("1.at.1") == 4096);
  CHECK(said.number("1.angle") == 0);
  CHECK(said.number("1.size.0") == 10);
  CHECK(said.number("1.size.1") == 1);
  CHECK(said.number("1.size.2") == 1);
  // what was there before has to fit the others as well
  REQUIRE(change(box, {.x = 100, .y = 100, .size = {50, 50, 50}}));
  REQUIRE(change(box, {.x = 100, .y = 100, .size = {10, 10, NAN}}));
  CHECK(Said(sl_flat_things()).number("1.size.2") == 10);
  CHECK(!change(99999, {}));
  CHECK(sl_flat_write(box, "a", 1) == 0);

  // a text is upright, and has only the letters that the font has
  const int text = sl_flat_add(kText, 10, 10);
  CHECK(sl_flat_write(text, "\xc3\xa9t\xf0\x9f\x98\x80\t", 8) == 1);
  REQUIRE(change(text, {.x = 10, .y = 10, .angle = 1, .size = {2.4f, NAN, 5}}));
  const Said with_text(sl_flat_things());
  CHECK(with_text.text("2.text") == "?t??"); // (one for each letter, not for each byte)
  CHECK(with_text.number("2.angle") == 0);
  CHECK(with_text.number("2.size.0") == 2);
  CHECK(with_text.number("2.size.1") == 0); // which it has no use for
  CHECK(with_text.number("2.size.2") == 0);
  const std::string long_one(500, 'x');
  sl_flat_write(text, long_one.data(), long_one.size());
  CHECK(Said(sl_flat_things()).text("2.text").size() == 64);

  CHECK(sl_flat_remove(ball) == 1);
  CHECK(sl_flat_remove(ball) == 0);
  CHECK(Said(sl_flat_things()).count("") == 2);

  // there is an end to it, and all of them are drawn
  sl_flat_reset(0);
  for (int i = 0; i < 48; i++) {
    const int id = sl_flat_add(i % 2 == 0 ? kBox : kText, float(20 + 6 * i), float(20 + 4 * i));
    REQUIRE(id >= 0);
    if (i % 2 == 1)
      sl_flat_write(id, long_one.data(), 64);
  }
  CHECK(sl_flat_add(kBall, 0, 0) == -1);
  sl_flat_ground(1);
  const Said full(sl_flat_draw());
  CHECK(full.number("left_out") == 0);
  CHECK(full.number("drawn") == 48);
  sl_flat_reset(0);
  CHECK(Said(sl_flat_draw()).number("drawn") == 0);
}

TEST_CASE("what is grabbed goes where it is dragged") {
  begin();
  for (const auto &[zoom, angle] : {std::array{1.0f, 0.0f}, std::array{3.0f, 0.7f}}) {
    CAPTURE(zoom);
    begin();
    sl_flat_view(1, 100, 100, zoom, angle);
    const int bar = sl_flat_add(kBar, 100, 100), ball = sl_flat_add(kBall, 100, 100);
    REQUIRE(change(bar, {.x = 100, .y = 100, .angle = 1.5707963f + angle, .size = {30, 5, 0}}));
    REQUIRE(change(ball, {.x = 100, .y = 100, .size = {8}}));
    sl_flat_draw();
    // the ball is before the bar, which now is upright in the picture
    CHECK(sl_flat_grab(160, 120) == ball);
    CHECK(sl_flat_grab(160, 120 + 25 * zoom) == bar);
    CHECK(sl_flat_grab(160 + 25 * zoom, 120) == -1);
    CHECK(sl_flat_drag(0, 0) == 0);
    // its corners are told as they are in the picture
    const Said said(sl_flat_things());
    CHECK(said.number("0.corners.0.1") - said.number("0.corners.1.1") ==
          doctest::Approx(-60 * zoom).epsilon(0.001));
    // a finger may be 4 pixels beside something, however large that is in the picture
    CHECK(sl_flat_grab(160 + 5 * zoom + 3, 120 + 20 * zoom) == bar);
    CHECK(sl_flat_grab(160 + 5 * zoom + 6, 120 + 20 * zoom) == -1);
    // where it was grabbed stays below the finger
    CHECK(sl_flat_grab(160, 120 + 25 * zoom) == bar);
    CHECK(sl_flat_drag(100, 60) == 1);
    CHECK(sl_flat_drag(NAN, 60) == 0);
    sl_flat_draw();
    CHECK(sl_flat_grab(100, 60 - 25 * zoom) == bar);
    CHECK(sl_flat_grab(100, 60 - 50 * zoom) == bar);
    CHECK(sl_flat_grab(100, 60 + 15 * zoom) == -1);
    CHECK(sl_flat_grab(100, 60 - 62 * zoom) == -1);
    sl_flat_release();
    CHECK(sl_flat_drag(10, 10) == 0);
    CHECK(sl_flat_grab(100, 60) == bar);
    sl_flat_remove(bar);
    CHECK(sl_flat_drag(10, 10) == 0);
  }
  // a text is as large as its letters, whatever the camera
  begin();
  const int text = sl_flat_add(kText, 50, 50);
  sl_flat_write(text, "abcd", 4);
  REQUIRE(change(text, {.x = 50, .y = 50, .size = {2}}));
  sl_flat_view(1, 50, 50, 4, 1);
  sl_flat_draw();
  CHECK(sl_flat_grab(162, 122) == text);
  CHECK(sl_flat_grab(200, 130) == text);
  CHECK(sl_flat_grab(220, 130) == -1);
  CHECK(sl_flat_grab(150, 130) == -1);
  CHECK(sl_flat_grab(NAN, 0) == -1);
}

TEST_CASE("what is drawn is what the program says, to the last digit") {
  begin();
  const int text = sl_flat_add(kText, 0, 0), box = sl_flat_add(kBox, 0, 0);
  REQUIRE(change(text, {.x = 19.496f, .y = 7.004f, .size = {1}, .opacity = 0.333f}));
  REQUIRE(change(
      box, {.x = 1.0f / 3, .y = 100, .angle = 0.123456f, .size = {20.12345f, 9.87654f, 1.11111f}}));
  const Said said(sl_flat_things());
  CHECK(said.number("0.at.0") == doctest::Approx(19.5).epsilon(1e-6)); // (so it is a pixel further)
  CHECK(said.number("0.at.1") == 7);
  CHECK(said.number("0.opacity") == doctest::Approx(0.33).epsilon(1e-6));
  CHECK(said.number("1.at.0") == doctest::Approx(0.33).epsilon(1e-6));
  CHECK(said.number("1.angle") == doctest::Approx(0.1235).epsilon(1e-6));
  CHECK(said.number("1.size.0") == doctest::Approx(20.123).epsilon(1e-6));
  sl_flat_view(1, 10.006f, 1.0f / 3, 1.23456f, 0.77777f);
  const std::string program = sl_flat_program();
  for (const std::string part :
       {"Vector(19.5f, 7.0f)", ".half = Vector(19.012f, 8.766f), .radius = 1.111f",
        ".at = Vector(10.01f, 0.33f)", ".zoom = 1.2346f, .angle = 0.7778f"})
    CHECK_MESSAGE(program.find(part) != std::string::npos, program);
  // also where something is dragged to
  sl_flat_view(0, 0, 0, 1, 0);
  sl_flat_draw();
  REQUIRE(sl_flat_grab(0.333f, 100) == box);
  sl_flat_drag(200.123f, 100.456f);
  CHECK(Said(sl_flat_things()).number("1.at.0") == doctest::Approx(200.12).epsilon(1e-6));
}

TEST_CASE("a scene that was not moved is drawn without a camera, as its program says") {
  // (with one round the middle some of these are a pixel different, by rounding)
  begin();
  const int id = sl_flat_add(kBox, 0, 0);
  for (int i = 0; i < 40; i++) {
    CAPTURE(i);
    const float x = 5.25f + 7.37f * float(i), y = 187 - 4.13f * float(i);
    REQUIRE(change(id, {.x = x, .y = y, .angle = 0.2f, .size = {12, 8}, .color = 0xf800}));
    sl_flat_draw();
    const Said said(sl_flat_things()); // (it is rounded a little)
    const auto value = [&](const char *name) { return static_cast<float>(said.number(name)); };
    espp::render2d::Renderer renderer(
        {.width = 320, .height = 240, .background = espp::render2d::rgb565(32, 36, 48)});
    renderer.begin();
    renderer.draw(
        espp::collision::Box2<float>{.half = espp::render2d::Vector(12, 8)},
        espp::render2d::frame_at(espp::render2d::Vector(value("0.at.0"), value("0.at.1")), 0.2f),
        {.color = 0xf800});
    REQUIRE((picture_of(renderer) == picture()));
  }
}

TEST_CASE("another image that is where a former one was") {
  // The first one is taken out and forgotten, so that a later one may get its memory. (Nothing is
  // drawn in between)
  for (int i = 0; i < 20; i++) {
    begin();
    const auto plain = [](int red) {
      return painted(40, 40, [&](int, int) { return std::array{red, 0, 0, 255}; });
    };
    const Rgba first = plain(255), second = plain(80), third = plain(160);
    REQUIRE(sl_flat_image("a.png", 40, 40, first.data(), 0) == 1);
    const int id = sl_flat_add(kImage, 100, 100);
    sl_flat_draw();
    CHECK(pixel(100, 100)[0] == 255);
    sl_flat_remove(id);
    REQUIRE(sl_flat_image("b.png", 40, 40, second.data(), 0) == 1);
    REQUIRE(sl_flat_image("c.png", 40, 40, third.data(), 0) == 1);
    sl_flat_add(kImage, 100, 100);
    sl_flat_draw();
    REQUIRE(pixel(100, 100)[0] == 160 / 8 * 255 / 31);
  }
}

TEST_CASE("only what has changed is sent") {
  begin();
  REQUIRE(sample(256));
  sl_flat_reset(1);
  sl_flat_ground(1);
  const Said first(sl_flat_draw());
  CHECK(sent(first) == 320 * 240);
  CHECK(first.number("strips_made") == 6);
  CHECK(first.number("strips") == 6);
  const Said again(sl_flat_draw());
  CHECK(sent(again) == 0);
  CHECK(again.number("strips_made") == 0);
  const int ball = sl_flat_add(kBall, 200, 200);
  REQUIRE(change(ball, {.x = 200, .y = 200, .size = {6}}));
  const Said some(sl_flat_draw());
  CHECK(some.number("strips_made") == 2); // (it is on the line between two)
  CHECK(sent(some) >= 13 * 13);
  CHECK(sent(some) <= 64 * 32);
  const auto now = picture();
  REQUIRE(sl_flat_display(320, 240) == 1);
  CHECK(sent(Said(sl_flat_draw())) == 320 * 240);
  CHECK((picture() == now));
}

TEST_CASE("who begins again begins with the same scene") {
  begin();
  REQUIRE(sample(0));
  sl_flat_reset(1);
  sl_flat_draw();
  const auto first = picture();
  for (int i = 0; i < 3; i++) {
    sl_flat_reset(1);
    sl_flat_draw();
    CHECK((picture() == first));
  }
}

TEST_CASE("displays of other sizes") {
  begin();
  sl_flat_reset(1);
  CHECK(sl_flat_display(0, 100) == 0);
  CHECK(sl_flat_display(4000, 100) == 0);
  CHECK(sent(Said(sl_flat_draw())) > 0); // it has the one from before
  REQUIRE(sl_flat_display(135, 241) == 1);
  const Said said(sl_flat_draw());
  CHECK(sent(said) == 135 * 241);
  CHECK(said.number("strips") == 7);
}

TEST_CASE("the pinball table") {
  REQUIRE(sl_flat_display(320, 240) == 1);
  sl_flat_new_table();
  const Said begun(sl_flat_play(0, 0, 0, 0));
  CHECK(begun.number("waiting") == 1);
  CHECK(begun.number("balls") == 3);
  CHECK(sent(begun) == 320 * 240);
  CHECK(begun.number("drawn") > 40);
  // nothing but the mill moves before the ball is shot
  double mill = 0;
  for (int i = 0; i < 30; i++)
    mill = std::max(mill, sent(Said(sl_flat_play(1 / 60.0f, 0, 0, 0))));
  CHECK(mill > 0);
  CHECK(mill < 320 * 240 / 40);
  CHECK(sent(Said(sl_flat_play(0, 0, 0, 0))) == 0);
  // and a flipper is only a small part of the picture as well
  const double flipper = sent(Said(sl_flat_play(1 / 60.0f, 1, 0, 0)));
  CHECK(flipper > mill);
  CHECK(flipper < 320 * 240 / 10);
  CHECK(Said(sl_flat_play(1 / 60.0f, 4, 0, 0)).number("waiting") == 0);
  // someone who only presses both all the time loses in the end, but not without points
  double most = 0, score = 0, seconds = 0;
  for (; seconds < 900; seconds += 1 / 60.0) {
    const int frame = static_cast<int>(seconds * 60);
    const Said said(sl_flat_play(1 / 60.0f, (frame / 20 % 2) * 3 + (frame % 60 == 0) * 4, 0, 0));
    most = std::max(most, sent(said));
    score = said.number("score");
    if (said.number("balls") == 0)
      break;
  }
  CHECK(seconds > 3);
  CHECK(seconds < 900);
  CHECK(score > 0);
  CHECK(Said(sl_flat_play(0, 0, 0, 0)).number("best") == score);
  // no sense in these, but the mill turns on after them
  sl_flat_play(NAN, 7, 0, 0);
  sl_flat_play(-1, 0, 0, 0);
  CHECK(sent(Said(sl_flat_play(1 / 60.0f, 0, 0, 0))) > 0);
  // and a ball is not lost by a tilt that is no number
  sl_flat_new_table();
  sl_flat_play(1 / 60.0f, 4, 0, 0);
  for (int i = 0; i < 30; i++)
    sl_flat_play(1 / 60.0f, 0, NAN, i % 2 == 0 ? NAN : INFINITY);
  for (seconds = 0; seconds < 600 && Said(sl_flat_play(1 / 60.0f, 0, 0, 0)).number("balls") == 3;)
    seconds += 1 / 60.0;
  CHECK(seconds < 600);
  sl_flat_new_table();
  CHECK(Said(sl_flat_play(0, 0, 0, 0)).number("balls") == 3);
}
