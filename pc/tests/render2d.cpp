// Checks that the components which draw in 2D, and send only what has changed, are part of the
// installed library: render2d and dirty_regions. Their own tests are in components/*/test.

#include <cstdint>
#include <cstdio>
#include <vector>

#include "espp.hpp"

namespace {
int failures = 0;
void check(bool good, const char *what) {
  std::printf("%s %s\n", good ? "PASS" : "FAIL", what);
  failures += good ? 0 : 1;
}
} // namespace

int main() {
  using espp::render2d::frame_at;
  using espp::render2d::Vector;

  constexpr int kWidth = 64, kHeight = 48, kLines = 16;
  constexpr uint16_t kRed = espp::render2d::rgb565(255, 0, 0);
  espp::render2d::Renderer renderer(
      {.width = kWidth, .height = kHeight, .strip_height = kLines, .background = 0});
  espp::DirtyRegions dirty({.width = kWidth, .height = kHeight, .strip_height = kLines});
  check(renderer.is_valid() && dirty.is_valid(), "there is a renderer");
  std::vector<uint16_t> pixels(renderer.strip_pixels());

  // a picture with a box in it, and a text that stays the same
  const espp::collision::Box2<float> box{.half = Vector(4, 4)};
  const auto draw = [&](float x) {
    renderer.begin();
    renderer.draw(box, frame_at(Vector(x, 8)), {.color = kRed});
    renderer.draw_text("espp", Vector(2, 36), {.color = kRed});
  };
  draw(16);
  size_t sent = 0;
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    check(renderer.has_changed(strip) && renderer.render(strip, pixels), "a strip is made");
    sent += dirty.take(strip, pixels).count();
  }
  check(sent == static_cast<size_t>(kWidth * kHeight), "at first all of it is sent");

  draw(18);
  check(renderer.has_changed(0) && !renderer.has_changed(1) && !renderer.has_changed(2),
        "only where the box moves something has changed");
  renderer.render(0, pixels);
  check(pixels[8 * kWidth + 18] == kRed && pixels[8 * kWidth + 40] == 0, "the box is there");
  sent = dirty.take(0, pixels).count();
  check(sent > 0 && sent < static_cast<size_t>(kWidth * kLines), "and only a part of it is sent");

  std::printf("%s\n", failures == 0 ? "all passed" : "FAILED");
  return failures == 0 ? 0 : 1;
}
