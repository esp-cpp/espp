#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <optional>

#if defined(ESP_PLATFORM)
#include "logger.hpp"
#else
#include <cstdio>
#endif

#include "render2d_canvas.hpp"
#include "render2d_fonts.hpp"
#include "render2d_widgets.hpp"

namespace {
using namespace espp::render2d;
constexpr int kWidth = 320, kHeight = 176, kStripHeight = 8;
constexpr uint16_t kBlue = 0x5d5f, kGrey = 0x94f6;
constexpr widgets::Theme kTheme{};
std::array<uint16_t, kWidth * kStripHeight> pixels;
std::array<float, 160> samples;

/// What the texts are written with.
struct Fonts {
  Font label = kSmallFont; ///< Names and readouts.
  Font title = kSmallFont; ///< The title and the value in the ring.
  int scale = 2;           ///< Magnification of the title font.
};

/// Draw everything but the background on either canvas.
void draw(const Canvas auto &canvas, int charge, const Fonts &fonts) {
  using widgets::Align, widgets::Label;
  const int title_top = -fonts.title.height * fonts.scale / 2; // from the middle of the text
  const auto label = [&](int x, int middle, Align align = Align::Left) {
    return Label{.at = {x, middle - fonts.label.height / 2}, .align = align, .font = fonts.label};
  };
  widgets::indicator(canvas, {264, 12, 7, 7}, true, kTheme);
  widgets::Panel{.bounds = {6, 30, 116, 140}, .radius = 8}.draw(canvas, 0x10e6);
  //! [widgets example]
  widgets::Ring{.center = {64, 100}, .radius = 34, .width = 6}.draw(canvas, charge / 100.f, kTheme);
  Label{.at = {64, 100 + title_top},
        .align = Align::Center,
        .scale = fonts.scale,
        .font = fonts.title}
      .readout(canvas, charge, "%", kTheme.text);
  //! [widgets example]
  widgets::pill(canvas, {40, 149, 48, 5}, kBlue);
  widgets::Panel{.bounds = {128, 30, 186, 76}, .radius = 8}.draw(canvas, 0x10e6);
  widgets::sparkline(canvas, {139, 58, 164, 39}, samples, kTheme.accent);
  widgets::Panel{.bounds = {128, 112, 186, 58}, .radius = 8}.draw(canvas, 0x10e6);
  widgets::Segments{.bounds = {139, 142, 166, 14}, .count = 15, .gap = 2}.draw(
      canvas, .6f, {.accent = kTheme.highlight});
  label(303, 46, Align::Right).readout(canvas, -42, "DBM", kTheme.accent);
  label(303, 127, Align::Right).readout(canvas, 60, "%", kTheme.highlight);
  Label{.at = {10, 16 + title_top}, .scale = fonts.scale, .font = fonts.title}.draw(canvas, "ESPP",
                                                                                    kTheme.text);
  label(69, 16).draw(canvas, "WIDGETS  /  01", kGrey);
  label(277, 16).draw(canvas, "LIVE", kTheme.accent);
  label(18, 46).draw(canvas, "CHARGE", kTheme.text);
  label(139, 46).draw(canvas, "SIGNAL", kTheme.text);
  label(139, 127).draw(canvas, "LEVEL", kTheme.text);
}

/// Draw one picture directly into each strip and pass it to send() before reusing its storage.
void draw_directly(int charge, auto send) {
  for (int y = 0; y < kHeight; y += kStripHeight) {
    //! [raster example]
    Raster canvas(Rect{0, y, kWidth, kStripHeight}, [y](int x, int row, int count, uint16_t color) {
      std::fill_n(pixels.data() + (row - y) * kWidth + x, count, color);
    });
    canvas.gradient({0, 0, kWidth, kHeight}, 0x0864, 0x1085);
    draw(canvas, charge, {});
    //! [raster example]
    send(y, pixels);
  }
}

/// Draw one picture with smooth edges. Only strips that differ from the last one go to send().
void draw_smoothly(Renderer &renderer, int charge, auto send) {
  //! [renderer canvas example]
  renderer.begin();
  const RendererCanvas canvas(renderer);
  canvas.gradient({0, 0, kWidth, kHeight}, 0x0864, 0x1085);
  draw(canvas, charge, {.label = kFont16, .title = kFont24, .scale = 1});
  for (size_t strip = 0; strip < renderer.strips(); ++strip)
    if (renderer.has_changed(strip) && renderer.render(strip, pixels))
      send(renderer.first_line(strip), pixels);
  //! [renderer canvas example]
}

/// The picture has 38 things. Give the renderer room for some more.
constexpr Renderer::Config kConfig{.width = kWidth,
                                   .height = kHeight,
                                   .strip_height = kStripHeight,
                                   .max_things = 48,
                                   .max_corners = 256,
                                   .max_letters = 64,
                                   .background = std::nullopt};

void make_samples() {
  for (size_t i = 0; i < samples.size(); ++i) {
    const float t = static_cast<float>(i);
    samples[i] = .5f + .3f * std::sin(t * .09f) + .12f * std::cos(t * .31f);
  }
}
} // namespace

#if defined(ESP_PLATFORM)
extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Widgets Example", .level = espp::Logger::Verbosity::INFO});
  make_samples();
  // Replace this checksum sink with a synchronous LCD write on your board.
  uint32_t sum = 0;
  int strips = 0;
  const auto send = [&](int, const auto &strip) {
    sum = std::accumulate(strip.begin(), strip.end(), sum,
                          [](uint32_t hash, uint16_t pixel) { return hash * 31 + pixel; });
    ++strips;
  };
  draw_directly(75, send);
  logger.info("Frame checksum {:#010x}", sum);

  Renderer renderer(kConfig);
  for (int charge : {75, 76, 76}) {
    strips = 0;
    draw_smoothly(renderer, charge, send);
    logger.info("With smooth edges, at {} %: {} of {} strips have changed", charge, strips,
                renderer.strips());
  }
}
#else
int main() {
  FILE *file = std::fopen("widgets.rgb565", "wb");
  if (!file)
    return 1;
  make_samples();
  const auto send = [&](int, const auto &strip) {
    std::fwrite(strip.data(), sizeof(uint16_t), strip.size(), file);
  };
  draw_directly(75, send);
  Renderer renderer(kConfig);
  draw_smoothly(renderer, 75, send);
  const bool failed = std::ferror(file);
  return std::fclose(file) != 0 || failed;
}
#endif
