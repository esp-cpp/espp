#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "render2d_widgets.hpp"

namespace espp {
/// Page frames, navigation and controls for LCARS displays.
namespace lcars {

namespace detail {
// A narrow display face made from render2d's own bitmap. Double the height and add a pixel
// to the stems. Leave two pixels between letters for legibility on small panels.
constexpr auto make_panel_letters() {
  constexpr auto source = render2d::kSmallFont.lines;
  constexpr size_t rows = source.size() * 2;
  std::array<uint8_t, rows> lines{};
  for (size_t i = 0; i < source.size(); ++i) {
    const auto row = source[i];
    const uint8_t bold = row | (row >> 1);
    lines[2 * i] = bold;
    lines[2 * i + 1] = bold;
  }
  return lines;
}
inline constexpr auto kPanelLetters = make_panel_letters();
} // namespace detail

/// @brief Condensed panel lettering derived from the render2d small font, 8 × 16 per character.
inline constexpr render2d::Font kPanelFont{
    .lines = detail::kPanelLetters, .width = 8, .height = 16};

/// @brief Native RGB565 colors, or palette indices for an indexed Raster.
struct Theme {
  uint16_t background = 0x0000; ///< Body background and lettering on light controls.
  uint16_t header = 0xc51f;     ///< Title band and previous button.
  uint16_t footer = 0xfd48;     ///< Status band and next button.
  uint16_t accent = 0xfed3;     ///< Primary action and active marker.
  uint16_t muted = 0x9b34;      ///< Disabled buttons and inactive markers.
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
/// The default font accepts printable ASCII. Proportional fonts accept UTF-8.
/// Truncated labels end in two dots.
struct Status {
  std::string_view badge{};                ///< Short mode label in the top right.
  std::string_view message{};              ///< Status or measurement in the footer.
  std::string_view tag{};                  ///< Optional secondary label next to the title.
  Visibility action = Visibility::Enabled; ///< The application decides when an action is available.
  std::optional<Key> pressed{};            ///< Highlight a key without dispatching it.
  std::optional<uint16_t> badge_color{};   ///< Defaults to the accent color.
  std::optional<unsigned> tick{}; ///< Animate the left rail on displays at least 168 pixels tall.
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
  /// Use printable ASCII with the default font or UTF-8 with a proportional font.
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
    /// Frame labels including the action key. The small page numbers keep their own font.
    /// Keep the font data alive through rendering. A 16-pixel face fits all the bands.
    render2d::Font font = kPanelFont;
  };

  /// @brief Start on the first page.
  /// @param config Layout and page table, see Config.
  constexpr explicit Display(const Config &config)
      : config_(config)
      , valid_(validate(config)) {}

  /// @brief Check dimensions, font, page count and unique IDs. Invalid displays ignore drawing and
  /// input.
  constexpr bool is_valid() const { return valid_; }

  /// @brief Return the geometry, page table and colors used by this display.
  const Config &config() const { return config_; }

  /// @brief Return the selected page, or nullptr for an invalid configuration.
  constexpr const Page *current() const { return valid_ ? &config_.pages[index_] : nullptr; }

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
  constexpr Layout layout(const Status &state = {}) const {
    if (!valid_)
      return {};
    const int width = config_.width, height = config_.height;
    const int top = height - 35;
    constexpr int cap_width = 65;
    Layout result{.title = {0, 0, width - cap_width - 3, 18},
                  .badge = {width - cap_width, 0, cap_width, 18},
                  .body = {28, 28, width - 32, height - 68}};
    int left = 42, right = width;
    if (config_.navigation && config_.pages.size() > 1) {
      result.previous = {0, top, 29, 35};
      result.next = {32, top, 29, 35};
      left = 64;
    }
    if (has_action(state)) {
      right -= cap_width + 3;
      result.action = {right + 3, top, cap_width, 35};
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
    const auto body = layout(state).body;
    canvas.fill(body, config_.theme.background);
    if (canvas.visible(body))
      paint(current()->id, canvas.clipped(body), body, config_.theme);
    draw_frame(canvas, state);
  }

  /// @brief Repaint the frame around an existing image, preserving every pixel in Layout::body.
  /// @param canvas Existing surface, for example a camera or 3D view.
  /// @param state Snapshot for this picture.
  void draw_frame(const render2d::Canvas auto &canvas, const Status &state = {}) const {
    if (!valid_)
      return;
    const auto &colors = config_.theme;
    const auto area = layout(state);
    const auto &page = *current();
    // Erase stale text and the spaces between keys on a retained surface. The caller owns
    // every pixel of the body, including its corners.
    const auto body = area.body;
    canvas.fill({0, 0, config_.width, body.y}, colors.background);
    canvas.fill({0, body.y, body.x, body.height}, colors.background);
    const int right = body.x + body.width;
    canvas.fill({right, body.y, config_.width - right, body.height}, colors.background);
    const int bottom = body.y + body.height;
    canvas.fill({0, bottom, config_.width, config_.height - bottom}, colors.background);
    draw_header(canvas, area, page, state);
    draw_column(canvas, area, state);
    draw_footer(canvas, area, state);
    if (area.action.width)
      action_button(canvas, area.action, page.button, state);
  }

private:
  static constexpr bool validate(const Config &config) {
    if (config.width < 192 || config.width > 32767 || config.height < 128 ||
        config.height > 32767 || config.pages.empty() || !config.font.is_valid())
      return false;
    for (size_t i = 0; i < config.pages.size(); ++i)
      for (size_t j = 0; j < i; ++j)
        if (config.pages[i].id == config.pages[j].id)
          return false;
    return true;
  }

  constexpr bool has_action(const Status &state) const {
    const auto &page = *current();
    return state.action != Visibility::Hidden && page.action && !page.button.empty();
  }

  struct Fit {
    size_t bytes{};
    int width{};
  };

  // Stop at the first letter that does not fit. An advance is in pixels, a prefix in bytes.
  static Fit fit(const render2d::Font &font, std::string_view text, int width) {
    if (font.glyphs.empty()) {
      auto n = std::min(text.size(), static_cast<size_t>(width / font.width));
      n = std::min(n, text.substr(0, n).find('\n'));
      return {n, static_cast<int>(n) * font.width};
    }
    Fit result;
    while (!text.empty()) {
      const auto before = text.size();
      const auto code = font.take(text);
      if (code == '\n')
        break;
      const int advance = font.letter(code).advance;
      if (result.width + advance > width)
        break;
      result.bytes += before - text.size();
      result.width += advance;
    }
    return result;
  }

  const render2d::Font &band_font(int height) const {
    return config_.font.height <= height ? config_.font
           : kPanelFont.height <= height ? kPanelFont
                                         : render2d::kSmallFont;
  }

  // Font::letter substitutes the first glyph for missing characters. A substitution
  // must not hide a navigation key or turn a shortened measurement into a valid one.
  static int symbol_width(const render2d::Font &font, char code) {
    const auto index = static_cast<size_t>(code - static_cast<unsigned char>(font.first));
    if (font.glyphs.empty())
      return index < font.lines.size() / static_cast<size_t>(font.height) ? font.width : 0;
    if (index >= font.glyphs.size() - font.more.size() &&
        !std::binary_search(font.more.begin(), font.more.end(), static_cast<char16_t>(code)))
      return 0;
    const auto letter = font.letter(code);
    return letter.width && letter.height ? letter.advance : 0;
  }

  // Keep the body intact even on a precomposed image. Each inside curve ends in the gap
  // between the horizontal band and the body, never in the body itself.
  void draw_header(const render2d::Canvas auto &canvas, const Layout &area, const Page &page,
                   const Status &state) const {
    if (!canvas.visible({0, 0, config_.width, 48}))
      return;
    const auto &colors = config_.theme;
    const int height = area.title.height;
    const auto &font = band_font(height);
    // Leave space for the title even on the smallest display with a wide status tag.
    const auto tag_text = state.tag.empty() ? Fit{} : fit(font, state.tag, 40);
    int tag = state.tag.empty() ? 0 : font.glyphs.empty() ? 35 : std::max(35, tag_text.width + 11);
    // Keep room for a five-letter title such as POWER on the 192-pixel panel.
    constexpr int title_space = 44 + 8 + 5 * render2d::kSmallFont.width;
    if (tag > 35 && area.title.width - tag < title_space && &smaller(font, state.tag, 24) != &font)
      tag = 35;
    const int end = area.title.width - tag;
    const int available = end - 44;
    const auto title = fit(font, page.title, available);
    const int width =
        title.bytes == page.title.size() ? std::min(available, title.width + 10) : available;
    const int start = end - width;
    const auto band = canvas.clipped({0, 0, 44, area.body.y});
    band.rounded({0, 0, 44, 48}, {22, 0, 0, 0}, colors.header);
    const int divider = area.next.width ? area.next.x + area.next.width : 70;
    const int split = start - 13;
    const bool segment = split >= divider + 3 + height;
    const int radius = segment && area.next.width ? area.previous.width - 24 : 10;
    band.rounded({24, height, 20, 48 - height}, {radius, 0, 0, 0}, colors.background);
    canvas.fill({0, area.body.y, 24, 48 - area.body.y}, colors.header);
    if (start > 44)
      canvas.fill({44, 0, start - 44, height}, colors.header);
    // Keep the gaps between segments directly above those between navigation keys.
    if (segment) {
      const int left = area.next.width ? area.next.x : divider - height;
      canvas.fill({left - 3, 0, 3, height}, colors.background);
      canvas.fill({left, 0, divider - left, height}, colors.footer);
      canvas.fill({divider, 0, 3, height}, colors.background);
    }
    if (split >= 44) {
      canvas.fill({split, 0, 3, height}, colors.background);
      canvas.fill({split + 3, 0, 10, height}, colors.muted);
    }
    label(canvas, {start, 0, width, height}, page.title, colors.footer, title);
    if (tag) {
      const render2d::Rect bounds{end, 0, tag - 3, height};
      canvas.fill(bounds, colors.footer);
      label(canvas, bounds, state.tag, colors.background, tag_text);
    }
    const int cap = area.badge.height / 2;
    canvas.rounded(area.badge, {0, cap, cap, 0}, state.badge_color.value_or(colors.accent));
    label(canvas, area.badge, state.badge, colors.background);
    number(canvas, 36, index_ + 1, colors.background);
  }

  static void number(const render2d::Canvas auto &canvas, int y, size_t value, uint16_t color) {
    if (value > 999)
      return;
    const char digits[] = {char('0' + value / 100), char('0' + value / 10 % 10),
                           char('0' + value % 10)};
    const std::string_view text(digits, 3);
    render2d::widgets::Label{.at = {21, y}, .align = render2d::widgets::Align::Right}.draw(
        canvas, value > 99 ? text : text.substr(1), color);
  }

  void draw_column(const render2d::Canvas auto &canvas, const Layout &area,
                   const Status &state) const {
    const int height = area.message.y - 72;
    if (!canvas.visible({0, 51, 24, height}))
      return;
    const auto &colors = config_.theme;
    const int first = height / 4, last = height / 3;
    canvas.fill({0, 51, 24, first}, colors.footer);
    canvas.fill({0, 54 + first, 24, height - first - last - 6}, colors.muted);
    canvas.fill({0, 51 + height - last, 24, last}, colors.accent);
    if (last >= 12)
      number(canvas, 51 + height - 11, config_.pages.size(), colors.background);
    if (state.tick && height >= 61) {
      const int step = (height - first - last - 6) / 10;
      const int top = 54 + first;
      for (unsigned i = 0; i < 10; ++i)
        canvas.fill({14, top + int(i) * step, 10, step - 1},
                    i == *state.tick % 10 ? colors.text : colors.background);
    }
  }

  void draw_footer(const render2d::Canvas auto &canvas, const Layout &area,
                   const Status &state) const {
    const auto &colors = config_.theme;
    const int top = area.message.y;
    if (!canvas.visible({0, top - 18, config_.width, 53}))
      return;
    const bool arrows = area.previous.width != 0;
    const auto elbow = arrows && state.pressed == Key::Previous ? colors.text : colors.header;
    // The previous key is the end of the lower elbow. Keep its hit area in the footer.
    const int end = arrows ? area.previous.width : area.message.x;
    constexpr int rail_height = 6;
    const int bottom = top + area.message.height;
    const int rail_y = bottom - rail_height;
    // Finish the inside curve above the keys. With physical navigation it turns into
    // the rule below the message instead. Clip the cutout to the space below the plot.
    const int bend = area.body.y + area.body.height;
    const int inside = arrows ? top : rail_y;
    const int radius = arrows ? top - bend : 9;
    canvas.fill({0, top - 18, 24, bend - (top - 18)}, elbow);
    canvas.rounded({0, bend, end, bottom - bend}, {0, 0, 0, 17}, elbow);
    const int cutout = std::min(bend, inside - 2 * radius);
    canvas.clipped({24, bend, end - 24, inside - bend})
        .rounded({24, cutout, 2 * radius, inside - cutout}, {0, 0, 0, radius}, colors.background);
    if (arrows) {
      arrow(canvas, area.previous, "<");
      canvas.fill(area.next, state.pressed == Key::Next ? colors.text : colors.footer);
      arrow(canvas, area.next, ">");
    }
    const auto &message = area.message;
    const int right = message.x + message.width;
    const int cap = area.action.width ? 0 : rail_height / 2;
    canvas.fill({message.x, rail_y, message.width - 17, rail_height}, colors.footer);
    canvas.rounded({right - 14, rail_y, 14, rail_height}, {0, cap, cap, 0}, colors.header);
    label(canvas, message, state.message, colors.footer, {}, rail_height + 1);
  }

  void arrow(const render2d::Canvas auto &canvas, const render2d::Rect &area,
             std::string_view key) const {
    if (!canvas.visible(area))
      return;
    const auto &face = band_font(area.height);
    const int advance = symbol_width(face, key.front());
    const bool fits = advance > 0 && advance <= area.width - 8;
    const auto &font = fits ? face : kPanelFont;
    draw_text(canvas, area, key, config_.theme.background, font,
              area.x + area.width / 2 - (fits ? advance : kPanelFont.width) / 2, 0);
  }

  static void draw_text(const render2d::Canvas auto &canvas, const render2d::Rect &area,
                        std::string_view text, uint16_t color, const render2d::Font &font, int x,
                        int bottom) {
    const int margin = area.height - font.height;
    const int offset = margin / 2 + (font.glyphs.empty() && margin >= 2 ? 1 : 0);
    const int y = area.y + std::min(offset, margin - bottom);
    canvas.clipped(area).text(x, y, text, color, 1, font, 0);
  }

  // Prefer a whole line in a smaller font to a part of it, if that font has its letters.
  static const render2d::Font &smaller(const render2d::Font &face, std::string_view line,
                                       int width) {
    if (face.glyphs.empty())
      return render2d::kSmallFont;
    // Only inspect as much as could fit, plus one byte to detect overflow.
    const auto limit = static_cast<size_t>(width / render2d::kSmallFont.width);
    line = line.substr(0, limit + 1);
    line = line.substr(0, line.find('\n'));
    if (line.size() > limit ||
        !std::all_of(line.begin(), line.end(), [](char c) { return c >= ' ' && c <= '~'; }))
      return face;
    return face.height >= kPanelFont.height &&
                   line.size() <= static_cast<size_t>(width / kPanelFont.width)
               ? kPanelFont
               : render2d::kSmallFont;
  }

  // Reuse header measurements when the entire title or tag fits with its margins.
  // Only the left-aligned status line has a rule below the text.
  void label(const render2d::Canvas auto &canvas, const render2d::Rect &area, std::string_view text,
             uint16_t color, Fit measured = {}, int bottom = 0) const {
    if (!canvas.visible(area) || text.empty())
      return;
    const int width = area.width - 8;
    if (width <= 0)
      return;
    const bool center = bottom == 0;
    const auto &face = band_font(area.height - bottom);
    if (measured.bytes != text.size() || measured.width > width)
      measured = fit(face, text, width);
    // Only a width limit calls for a different face. A newline always ends the label.
    const bool overflow = measured.bytes < text.size() && text[measured.bytes] != '\n';
    const auto &font = overflow ? smaller(face, text, width) : face;
    if (&font != &face)
      measured = fit(font, text, width);
    if (measured.bytes == text.size()) {
      const int x = center ? area.x + area.width / 2 - measured.width / 2 : area.x + 4;
      draw_text(canvas, area, text, color, font, x, bottom);
      return;
    }

    // Reserve both dots before choosing the last complete character.
    const int dots = 2 * symbol_width(font, '.');
    const bool fits = dots > 0 && dots <= width;
    const int suffix = fits ? dots : 2 * render2d::kSmallFont.width;
    const auto prefix = fit(font, text.substr(0, measured.bytes), std::max(0, width - suffix));
    const int x = center ? area.x + area.width / 2 - (prefix.width + suffix) / 2 : area.x + 4;
    if (prefix.bytes)
      draw_text(canvas, area, text.substr(0, prefix.bytes), color, font, x, bottom);
    draw_text(canvas, area, "..", color, fits ? font : render2d::kSmallFont, x + prefix.width,
              bottom);
  }

  void action_button(const render2d::Canvas auto &canvas, const render2d::Rect &area,
                     std::string_view text, const Status &state) const {
    if (!canvas.visible(area))
      return;
    const auto &theme = config_.theme;
    const bool disabled = state.action == Visibility::Disabled;
    const auto fill = disabled                         ? theme.muted
                      : state.pressed == Key::Activate ? theme.text
                                                       : theme.accent;
    canvas.rounded(area, {0, 17, 17, 0}, fill);
    label(canvas, area, text, disabled ? theme.text : theme.background);
  }

  Config config_;
  bool valid_;
  size_t index_ = 0;
};
} // namespace lcars
} // namespace espp
