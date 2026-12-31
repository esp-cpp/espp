#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "render2d_widgets.hpp"

namespace espp {
/// Page frames, navigation and controls for LCARS displays.
namespace lcars {

/// @brief Native RGB565 colors, or palette indices for an indexed Raster.
struct Theme {
  uint16_t background = 0x0843; ///< Body background and lettering on light controls.
  uint16_t header = 0xc51f;     ///< Title band and previous button.
  uint16_t footer = 0xfd48;     ///< Status band and next button.
  uint16_t accent = 0x97ff;     ///< Primary action and active marker.
  uint16_t muted = 0x39ac;      ///< Disabled buttons and inactive markers.
  uint16_t text = 0xfffe;       ///< Pressed buttons and lettering on dark controls.
};

/// @brief Logical presses independent of the input device.
enum class Key {
  Previous, ///< Go back one page, wrapping at the beginning.
  Next,     ///< Go forward one page, wrapping at the end.
  Activate, ///< Request the current page's action.
};

/// @brief Appearance and availability of the page action.
enum class Visibility {
  Enabled,  ///< Draw the button and accept presses.
  Disabled, ///< Draw a muted button and ignore presses.
  Hidden,   ///< Give the whole footer to the status message.
};

/// @brief Values for one picture. Keep them unchanged while drawing the strips of that picture.
struct Status {
  std::string_view badge{};                ///< Short mode label in the top right.
  std::string_view message{};              ///< Status or measurement in the footer.
  std::string_view tag{};                  ///< Optional secondary label next to the title.
  Visibility action = Visibility::Enabled; ///< The application decides when an action is available.
  std::optional<Key> pressed{};            ///< Highlight a key without dispatching it.
  std::optional<uint16_t> badge_color{};   ///< Defaults to the accent color.
  std::optional<unsigned> tick{};          ///< Animate the right rail, one step per tick.
};

/// @brief Bounds in logical display pixels, shared by drawing and hit testing.
/// Empty rectangles denote controls that are hidden.
struct Layout {
  render2d::Rect title{};    ///< Title band.
  render2d::Rect badge{};    ///< Mode label.
  render2d::Rect body{};     ///< Area available to a page, in absolute coordinates.
  render2d::Rect previous{}; ///< Back button.
  render2d::Rect next{};     ///< Forward button.
  render2d::Rect message{};  ///< Status band.
  render2d::Rect action{};   ///< Primary button.
};

/**
 * @brief Draw a themed frame around application content and route input to the displayed page.
 * @tparam Id Comparable page identifier, for example an application enum.
 * @tparam Action Value returned to the application on activation.
 *
 * Page order defines navigation. No frame buffer or input task is allocated here. Give draw()
 * a Raster for each strip, or a RendererCanvas once between begin() and render(). In either case
 * provide a stable snapshot and handle input outside drawing. Actions are requests: the application
 * still checks its live state before acting.
 *
 * \section lcars_example Example
 * \snippet lcars_example.cpp lcars example
 */
template <typename Id, typename Action> class Display {
public:
  /// @brief One entry in the navigation order. The label and action go together.
  struct Page {
    Id id{};                        ///< Unique stable ID.
    std::string_view title{};       ///< Single-line title.
    std::string_view button{};      ///< Single-line action label. Empty hides the button.
    std::optional<Action> action{}; ///< Omit to leave the page without an action.
  };

  /// @brief Display geometry, borrowed pages and colors.
  struct Config {
    int width = 240;               ///< Logical width in pixels, 192 to 32767.
    int height = 240;              ///< Logical height in pixels, 128 to 32767.
    std::span<const Page> pages{}; ///< Nonempty table. Keep it and all strings alive and unchanged.
    Theme theme{};                 ///< Colors copied at construction.
    bool navigation = true;        ///< Show previous and next buttons for touch navigation.
  };

  /// @brief Start on the first page.
  /// @param config Layout and page table, see Config.
  constexpr explicit Display(const Config &config)
      : config_(config)
      , valid_(validate(config)) {}

  /// @brief Check dimensions, page count and unique IDs. Invalid displays ignore drawing and input.
  constexpr bool is_valid() const { return valid_; }

  /// @brief Return the geometry, page table and colors used by this display.
  const Config &config() const { return config_; }

  /// @brief Return the selected page, or nullptr for an invalid configuration.
  const Page *current() const { return valid_ ? &config_.pages[index_] : nullptr; }

  /// @brief Select by ID, leaving the current page unchanged for an unknown ID.
  /// @param id Page identifier.
  /// @return Whether the page was found.
  bool select(const Id &id) {
    if (!valid_)
      return false;
    for (size_t i = 0; i < config_.pages.size(); ++i) {
      if (config_.pages[i].id == id) {
        index_ = i;
        return true;
      }
    }
    return false;
  }

  /// @brief Compute the rectangles for the current page. Right and bottom edges are exclusive.
  /// @param state Determines whether the action has space reserved in the footer.
  /// @return Empty rectangles for an invalid configuration.
  Layout layout(const Status &state = {}) const {
    if (!valid_)
      return {};
    const int width = config_.width, height = config_.height;
    const int top = height - 35;
    Layout result{.title = {0, 0, width - 66, 25},
                  .badge = {width - 63, 0, 63, 25},
                  .body = {10, 28, width - 20, height - 68}};
    int left = 18, right = width;
    if (config_.navigation && config_.pages.size() > 1) {
      result.previous = {0, top, 29, 35};
      result.next = {32, top, 29, 35};
      left = 64;
    }
    if (has_action(state)) {
      right -= 68;
      result.action = {right + 3, top, 65, 35};
    }
    result.message = {left, top, right - left, 35};
    return result;
  }

  /// @brief Resolve a logical button. Physical navigation also works with hidden arrow buttons.
  /// @param key Debounced key event.
  /// @param state Same availability rules as for the displayed picture.
  /// @return The requested action, or no value for navigation and ignored presses.
  std::optional<Action> press(Key key, const Status &state = {}) {
    if (!valid_)
      return std::nullopt;
    const auto count = config_.pages.size();
    switch (key) {
    case Key::Next:
      index_ = (index_ + 1) % count;
      break;
    case Key::Previous:
      index_ = index_ ? index_ - 1 : count - 1;
      break;
    case Key::Activate:
      if (state.action == Visibility::Enabled && has_action(state))
        return current()->action;
      break;
    }
    return std::nullopt;
  }

  /// @brief Find an enabled button without changing pages.
  /// @param x Logical column.
  /// @param y Logical row.
  /// @param state Current action availability.
  /// @return Key for the hit rectangle, or no value outside the enabled controls.
  std::optional<Key> hit_test(int x, int y, const Status &state = {}) const {
    const auto area = layout(state);
    const auto contains = [x, y](const render2d::Rect &r) {
      return x >= r.x && y >= r.y && x < r.x + r.width && y < r.y + r.height;
    };
    if (contains(area.previous))
      return Key::Previous;
    if (contains(area.next))
      return Key::Next;
    if (state.action == Visibility::Enabled && contains(area.action))
      return Key::Activate;
    return std::nullopt;
  }

  /// @brief Handle a tap at logical pixel (x, y) using the same rules as press().
  std::optional<Action> tap(int x, int y, const Status &state = {}) {
    const auto key = hit_test(x, y, state);
    return key ? press(*key, state) : std::nullopt;
  }

  /// @brief Clear the surface, draw the page inside the body and add the frame.
  /// @param canvas Drawing surface in absolute coordinates.
  /// @param state Labels, animation and button availability.
  /// @param paint Callable taking (page id, clipped canvas, body rectangle, theme).
  /// Called only for strips intersecting the body. It must not advance the application state.
  template <typename Paint>
  void draw(const render2d::Canvas auto &canvas, const Status &state, Paint &&paint) const {
    if (!valid_)
      return;
    canvas.fill({0, 0, config_.width, config_.height}, config_.theme.background);
    const auto body = layout(state).body;
    if (canvas.visible(body))
      paint(current()->id, canvas.clipped(body), body, config_.theme);
    draw_frame(canvas, state);
  }

  /// @brief Draw just the controls and rails over an existing image.
  /// @param canvas Existing surface, for example a camera or 3D view.
  /// @param state Snapshot for this picture.
  void draw_frame(const render2d::Canvas auto &canvas, const Status &state = {}) const {
    if (!valid_)
      return;
    const auto &colors = config_.theme;
    const auto area = layout(state);
    const auto &page = *current();
    canvas.fill(area.title, colors.header);
    canvas.fill({9, 0, 5, 25}, colors.background);
    const int tag = state.tag.empty() ? 0 : 32;
    label(canvas, {15, 0, area.title.width - 15 - tag, 25}, page.title, colors.background, false);
    if (tag)
      label(canvas, {area.title.width - tag, 0, tag, 25}, state.tag, colors.background);
    canvas.rounded(area.badge, {0, 12, 12, 0}, state.badge_color.value_or(colors.accent));
    label(canvas, area.badge, state.badge, colors.background);

    const int height = area.body.height / 10;
    for (int i = 0; i < 10; ++i) {
      const int y = 30 + i * height;
      const auto color = i < 4 ? colors.footer : i < 7 ? colors.muted : colors.header;
      canvas.fill({0, y, 8, height - 3}, color);
      const bool lit = state.tick && *state.tick % 10 == static_cast<unsigned>(i);
      canvas.fill({config_.width - 8, y, 8, height - 3}, lit     ? colors.text
                                                         : i % 3 ? colors.header
                                                                 : colors.accent);
    }

    if (area.previous.width) {
      button(canvas, area.previous, "<", Key::Previous, colors.header, state);
      button(canvas, area.next, ">", Key::Next, colors.footer, state);
    } else {
      canvas.fill({0, area.message.y, 14, area.message.height}, colors.header);
    }
    canvas.fill(area.message, colors.footer);
    label(canvas, area.message, state.message, colors.background, false);
    if (area.action.width)
      button(canvas, area.action, page.button, Key::Activate, colors.accent, state);
  }

private:
  static constexpr bool validate(const Config &config) {
    if (config.width < 192 || config.width > 32767 || config.height < 128 ||
        config.height > 32767 || config.pages.empty())
      return false;
    for (size_t i = 0; i < config.pages.size(); ++i)
      for (size_t j = 0; j < i; ++j)
        if (config.pages[i].id == config.pages[j].id)
          return false;
    return true;
  }

  bool has_action(const Status &state) const {
    const auto &page = *current();
    return state.action != Visibility::Hidden && page.action && !page.button.empty();
  }

  static void label(const render2d::Canvas auto &canvas, const render2d::Rect &area,
                    std::string_view text, uint16_t color, bool center = true) {
    using namespace render2d::widgets;
    if (!canvas.visible(area) || text.empty())
      return;
    const int width = area.width - 8;
    const int scale = text.size() <= static_cast<size_t>(width / 12) ? 2 : 1;
    const int x = center ? area.x + area.width / 2 : area.x + 4;
    Label{.at = {x, area.y + (area.height - 7 * scale) / 2},
          .align = center ? Align::Center : Align::Left,
          .scale = scale}
        .draw(canvas.clipped(area), text.substr(0, width / (scale * 6)), color);
  }

  void button(const render2d::Canvas auto &canvas, const render2d::Rect &area,
              std::string_view text, Key key, uint16_t color, const Status &state) const {
    if (!canvas.visible(area))
      return;
    const auto &theme = config_.theme;
    const bool disabled = key == Key::Activate && state.action == Visibility::Disabled;
    const auto fill = disabled ? theme.muted : state.pressed == key ? theme.text : color;
    render2d::widgets::pill(canvas, area, fill);
    label(canvas, area, text, disabled ? theme.text : theme.background);
  }

  Config config_;
  bool valid_;
  size_t index_ = 0;
};
} // namespace lcars
} // namespace espp
