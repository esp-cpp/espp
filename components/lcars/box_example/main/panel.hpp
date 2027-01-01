#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>

#include "lcars.hpp"
#include "render2d_canvas.hpp"
#include "render2d_instruments.hpp"

namespace panel {
using namespace espp;
using namespace espp::render2d;
constexpr int kWidth = 320, kHeight = 240, kRows = 16;
constexpr Renderer::Config kConfig{.width = kWidth,
                                   .height = kHeight,
                                   .strip_height = kRows,
                                   .max_things = 224,
                                   .max_corners = 512};

enum class Page { Contacts, Range, Signal, Power, Timing };
enum class Action { Hold, Units, Gain, Load, Test };
using Screen = lcars::Display<Page, Action>;
constexpr Screen::Page kPages[] = {{Page::Contacts, "CONTACTS", "HOLD", Action::Hold},
                                   {Page::Range, "RANGE", "UNIT", Action::Units},
                                   {Page::Signal, "SIGNAL", "GAIN", Action::Gain},
                                   {Page::Power, "POWER", "LOAD", Action::Load},
                                   {Page::Timing, "TIMING", "TEST", Action::Test}};
constexpr size_t kScenes = std::size(kPages) - 1;
constexpr uint16_t kAqua = 0x77d9, kGrid = 0x21cb;
constexpr widgets::Theme kColors{
    .grid = kGrid, .muted = 0x322d, .accent = kAqua, .highlight = 0xfd48};

/// Mean work per picture, including any wait for the previous SPI transfer.
struct Result {
  unsigned work_us{}, pixels{};
};
using Results = std::array<Result, kScenes>;

/// State owned by the drawing task. All readings except timings are simulated.
class Panel {
public:
  Page page() const { return display_.current()->id; }
  bool select(Page id) { return display_.select(id); }

  void advance(unsigned elapsed_ms) {
    if (!held())
      time_ms_ = (time_ms_ + elapsed_ms) % 600000;
  }

  bool held() const { return page() == Page::Contacts && hold_; }

  /// Only a release on the same key activates it. A horizontal swipe starts in the plot.
  bool touch(bool down, int x, int y) {
    if (down) {
      start_ = {x, y};
      pressed_ = display_.hit_test(x, y);
      touching_ = true;
      return false;
    }
    if (!touching_)
      return false;
    touching_ = false;
    const auto key = pressed_;
    pressed_.reset();
    const auto body = display_.layout().body;
    if (!key && start_.x >= body.x && start_.x < body.x + body.width && start_.y >= body.y &&
        start_.y < body.y + body.height && std::abs(x - start_.x) >= 48 &&
        std::abs(y - start_.y) < 40) {
      display_.press(x < start_.x ? lcars::Key::Next : lcars::Key::Previous);
    } else if (key && key == display_.hit_test(x, y)) {
      if (const auto action = display_.tap(x, y)) {
        switch (*action) {
        case Action::Hold:
          hold_ = !hold_;
          break;
        case Action::Units:
          inches_ = !inches_;
          break;
        case Action::Gain:
          high_ = !high_;
          break;
        case Action::Load:
          load_ = !load_;
          break;
        case Action::Test:
          return true;
        }
      }
    }
    return false;
  }

  void draw(Renderer &renderer, const Results &results, bool testing = false) const {
    const bool timing = page() == Page::Timing;
    const lcars::Status status{
        .badge = testing  ? "TEST"
                 : timing ? "CPU"
                          : "SIM",
        .message = testing ? "MEASURING" : message(),
        .tag = held() ? "HOLD" : "",
        .action = testing ? lcars::Visibility::Disabled : lcars::Visibility::Enabled,
        .pressed = pressed_,
        .tick = timing ? std::nullopt : std::optional<unsigned>(time_ms_ / 100)};
    renderer.begin();
    display_.draw(
        RendererCanvas(renderer), status,
        [&](Page id, const auto &canvas, Rect, const lcars::Theme &theme) {
          const float t = time_ms_ * .001f;
          const auto text = [&](int x, int y, std::string_view value, uint16_t color) {
            widgets::Label{.at = {x, y}, .font = lcars::kPanelFont}.draw(canvas, value, color);
          };
          const auto reading = [&](int x, int y, int value, const char *unit) {
            widgets::Label{.at = {x, y}, .scale = 2}.readout(canvas, value, unit, theme.text);
          };
          switch (id) {
          case Page::Contacts: {
            constexpr PixelPoint contacts[] = {{155, 77}, {92, 145}, {136, 126}};
            instruments::Radar{.center = {119, 114}, .radius = 78}.draw(canvas, t * 2, kColors,
                                                                        contacts);
            for (auto p : contacts)
              instruments::Target{.center = p, .radius = 8, .arm = 4, .width = 1}.draw(
                  canvas, theme.footer);
            canvas.line(163, 69, 190, 42, theme.footer);
            canvas.line(190, 42, 212, 42, theme.footer);
            text(219, 36, "A-01", theme.footer);
            text(215, 77, "RANGE", theme.header);
            reading(215, 99, 145, "CM");
            text(215, 138, "BEARING", theme.header);
            reading(215, 160, 44, "DEG");
            break;
          }
          case Page::Range: {
            std::array<uint16_t, 64> cells{};
            int nearest = 255;
            for (int i = 0; i < 64; ++i) {
              const float x = i % 8 - 3.5f - 2 * std::sin(t), y = i / 8 - 3.5f - 2 * std::cos(t);
              const int cm = 45 + int(23 * std::sqrt(x * x + y * y));
              nearest = std::min(nearest, cm);
              cells[i] = cm < 70    ? theme.footer
                         : cm < 95  ? theme.header
                         : cm < 120 ? kAqua
                         : cm < 145 ? 0x3414
                                    : kGrid;
            }
            instruments::Heatmap{.bounds = {40, 34, 160, 160}}.draw(canvas, cells);
            for (int i = 1; i < 8; ++i) {
              canvas.fill({40 + i * 20, 34, 2, 160}, theme.background);
              canvas.fill({40, 34 + i * 20, 160, 2}, theme.background);
            }
            text(215, 62, "NEAREST", theme.header);
            reading(215, 91, inches_ ? (nearest * 100 + 127) / 254 : nearest,
                    inches_ ? "IN" : "CM");
            text(215, 144, "64 ZONES", theme.footer);
            break;
          }
          case Page::Signal: {
            std::array<float, 96> trace{};
            for (size_t i = 0; i < trace.size(); ++i)
              trace[i] = .5f + (high_ ? .42f : .21f) * std::sin(i * .23f + t * 3);
            text(40, 36, "WAVEFORM", theme.header);
            text(239, 36, high_ ? "GAIN 2X" : "GAIN 1X", theme.footer);
            for (int i = 0; i <= 8; ++i)
              canvas.fill({40 + i * 33, 64, 1, 129}, kGrid);
            for (int i = 0; i <= 4; ++i)
              canvas.fill({40, 64 + i * 32, 265, 1}, kGrid);
            instruments::scope(canvas, {40, 64, 265, 129}, trace, kAqua);
            break;
          }
          case Page::Power: {
            const int charge = 76 + int(12 * std::sin(t));
            widgets::Ring{.center = {103, 114}, .radius = 59, .width = 10}.draw(
                canvas, charge / 100.f, kColors);
            widgets::Label{.at = {103, 107}, .align = widgets::Align::Center, .scale = 2}.readout(
                canvas, charge, "%", theme.text);
            text(183, 61, "CELL 01", theme.header);
            widgets::Segments{.bounds = {183, 94, 120, 18}, .count = 12, .gap = 2}.draw(
                canvas, charge / 100.f, kColors);
            reading(183, 138, load_ ? 460 : 80, "MA");
            break;
          }
          case Page::Timing:
            text(36, 34, "PAGE", theme.header);
            text(146, 34, "WORK US", theme.header);
            text(237, 34, "PIXELS", theme.header);
            for (size_t i = 0; i < results.size(); ++i) {
              const int y = 65 + int(i) * 34;
              text(36, y, kPages[i].title, theme.footer);
              char value[12];
              std::snprintf(value, sizeof(value), "%u", results[i].work_us);
              text(146, y, value, theme.text);
              std::snprintf(value, sizeof(value), "%u", results[i].pixels);
              text(237, y, value, kAqua);
              canvas.fill({36, y + 21, 268, 1}, kGrid);
            }
            break;
          }
        });
  }

private:
  const char *message() const {
    switch (page()) {
    case Page::Contacts:
      return hold_ ? "SWEEP PAUSED" : "3 RETURNS";
    case Page::Range:
      return inches_ ? "INCHES" : "CENTIMETERS";
    case Page::Signal:
      return high_ ? "HIGH GAIN" : "LOW GAIN";
    case Page::Power:
      return load_ ? "LOAD ON" : "LOAD OFF";
    case Page::Timing:
      return "MEAN / FRAME";
    }
    return "";
  }

  Screen display_{{.width = kWidth, .height = kHeight, .pages = kPages}};
  unsigned time_ms_ = 0;
  bool hold_ = false, inches_ = false, high_ = false, load_ = false, touching_ = false;
  PixelPoint start_{};
  std::optional<lcars::Key> pressed_{};
};
} // namespace panel
