// Keep the page labels alive for the display and issue commands to the same renderer as render2d.
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "lcars.hpp"
#include "render2d_canvas.hpp"
#include "render2d_renderer.h"

namespace py = pybind11;

namespace espp::python_lcars {
using Panel = lcars::Display<std::string_view, std::string_view>;

struct Page {
  std::string id, title, button;
  std::optional<std::string> action;
};

struct Status {
  std::string badge, message, tag;
  lcars::Visibility action;
  std::optional<lcars::Key> pressed;
  std::optional<uint16_t> badge_color;
  std::optional<unsigned> tick;

  lcars::Status view() const { return {badge, message, tag, action, pressed, badge_color, tick}; }
};

class Display {
public:
  Display(int width, int height, std::vector<Page> pages, lcars::Theme theme, bool navigation,
          std::shared_ptr<python_2d::Font> font)
      : pages_(std::move(pages))
      , views_(make_views(pages_))
      , font_(std::move(font))
      , panel_(
            {width, height, views_, theme, navigation, font_ ? font_->look : lcars::kPanelFont}) {
    if (!panel_.is_valid())
      throw py::value_error("Expected width >= 192, height >= 128, both <= 32767 and one or more "
                            "pages with unique IDs and a valid font");
  }
  Display(const Display &) = delete;
  Display &operator=(const Display &) = delete;

  Panel &panel() { return panel_; }

  auto body() const {
    const auto area = panel_.layout().body;
    return std::make_tuple(area.x, area.y, area.width, area.height);
  }

  void draw_frame(python_2d::Renderer &target, const Status &state) const {
    const auto &config = target.renderer.config();
    if (config.width != panel_.config().width || config.height != panel_.config().height)
      throw py::value_error("Display and renderer sizes must agree");
    if (font_)
      target.keep(font_->lines);
    panel_.draw_frame(render2d::RendererCanvas(target.renderer), state.view());
  }

private:
  static std::vector<Panel::Page> make_views(const std::vector<Page> &pages) {
    std::vector<Panel::Page> views;
    views.reserve(pages.size());
    for (const auto &page : pages)
      views.push_back({page.id, page.title, page.button, page.action});
    return views;
  }

  const std::vector<Page> pages_;
  const std::vector<Panel::Page> views_;
  const std::shared_ptr<python_2d::Font> font_;
  Panel panel_;
};
} // namespace espp::python_lcars

void py_init_lcars(py::module &m) {
  using namespace espp::python_lcars;
  using namespace pybind11::literals;
  using espp::lcars::Key;
  using espp::lcars::Theme;
  using espp::lcars::Visibility;
  auto lcars = m.def_submodule("lcars", "Themed pages and controls for render2d.");
  py::enum_<Key>(lcars, "Key")
      .value("Previous", Key::Previous)
      .value("Next", Key::Next)
      .value("Activate", Key::Activate);
  py::enum_<Visibility>(lcars, "Visibility")
      .value("Enabled", Visibility::Enabled)
      .value("Disabled", Visibility::Disabled)
      .value("Hidden", Visibility::Hidden);
  py::class_<Theme>(lcars, "Theme", "RGB565 colors copied when constructing a display.")
      .def(py::init<uint16_t, uint16_t, uint16_t, uint16_t, uint16_t, uint16_t>(),
           "background"_a = Theme{}.background, "header"_a = Theme{}.header,
           "footer"_a = Theme{}.footer, "accent"_a = Theme{}.accent, "muted"_a = Theme{}.muted,
           "text"_a = Theme{}.text)
      .def_readwrite("background", &Theme::background)
      .def_readwrite("header", &Theme::header)
      .def_readwrite("footer", &Theme::footer)
      .def_readwrite("accent", &Theme::accent)
      .def_readwrite("muted", &Theme::muted)
      .def_readwrite("text", &Theme::text);
  py::class_<Page>(lcars, "Page", "A string ID, title and optional action button.")
      .def(py::init<std::string, std::string, std::string, std::optional<std::string>>(), "id"_a,
           "title"_a, "button"_a = "", "action"_a = py::none())
      .def_readonly("id", &Page::id)
      .def_readonly("title", &Page::title)
      .def_readonly("button", &Page::button)
      .def_readonly("action", &Page::action);
  py::class_<Status>(lcars, "Status", "Labels and input state for one picture.")
      .def(py::init<std::string, std::string, std::string, Visibility, std::optional<Key>,
                    std::optional<uint16_t>, std::optional<unsigned>>(),
           "badge"_a = "", "message"_a = "", "tag"_a = "", "action"_a = Visibility::Enabled,
           "pressed"_a = py::none(), "badge_color"_a = py::none(), "tick"_a = py::none())
      .def_readwrite("badge", &Status::badge)
      .def_readwrite("message", &Status::message)
      .def_readwrite("tag", &Status::tag)
      .def_readwrite("action", &Status::action)
      .def_readwrite("pressed", &Status::pressed)
      .def_readwrite("badge_color", &Status::badge_color)
      .def_readwrite("tick", &Status::tick);
  py::class_<Display>(lcars, "Display", "Page navigation shared by logical keys and taps.")
      .def(py::init<int, int, std::vector<Page>, Theme, bool,
                    std::shared_ptr<espp::python_2d::Font>>(),
           "width"_a, "height"_a, "pages"_a, "theme"_a = Theme{}, "navigation"_a = true,
           "font"_a = py::none())
      .def_property_readonly(
          "current", [](Display &d) { return d.panel().current()->id; }, "Selected page ID.")
      .def_property_readonly("body", &Display::body, "Content rectangle (x, y, width, height).")
      .def(
          "select", [](Display &d, std::string_view id) { return d.panel().select(id); }, "id"_a)
      .def(
          "press",
          [](Display &d, Key key, const Status &s) { return d.panel().press(key, s.view()); },
          "key"_a, "status"_a = Status{}, "Navigate or return the requested action ID.")
      .def(
          "hit_test",
          [](Display &d, int x, int y, const Status &s) {
            return d.panel().hit_test(x, y, s.view());
          },
          "x"_a, "y"_a, "status"_a = Status{}, "Look up a key without pressing it.")
      .def(
          "tap",
          [](Display &d, int x, int y, const Status &s) { return d.panel().tap(x, y, s.view()); },
          "x"_a, "y"_a, "status"_a = Status{}, "Press the key at (x, y).")
      .def("draw_frame", &Display::draw_frame, "renderer"_a, "status"_a = Status{},
           "Draw the controls around your content between begin() and picture().");
}
