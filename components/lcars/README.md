# LCARS Component

[![Badge](https://components.espressif.com/components/espp/lcars/badge.svg)](https://components.espressif.com/components/espp/lcars)

Build a page-based instrument panel with a title, mode badge, side indicators, status
and buttons. The application supplies the data and draws the middle of each page.
Each display has its own selection and colors.

![Contact scanner](./example/picture.png)
![Power console](./console_example/picture.png)

## Design references

The curved column and separated controls draw on the [Enterprise-D engineering keypad](https://propstoreauction.com/lot-details/index/catalog/319/lot/89031/Lot-328-Star-Trek-The-Next-Generation-T-V-Series-1987-1994-Main-Engineering-Master-Systems-Display-Table-LCARS-Keypad-Panel).
The [Okudagram collection](https://wrathofdhanprops.blogspot.com/2018/06/okudagrams-part-ii-creating-24th.html)
and [TNG desktop monitors](https://www.ex-astris-scientia.org/inconsistencies/monitors_tng.htm)
inspired the dark plotting area, narrow lettering and leader lines. The examples draw
their own graphics with render2d.

## Using the component

Include `lcars.hpp` and require `lcars` in an ESP-IDF project. On the host, link
`espp::espp` and include `lcars.hpp` or `espp.hpp`.

```cpp
enum class Page { Level, History };
enum class Action { Reset };
using Screen = espp::lcars::Display<Page, Action>;
constexpr Screen::Page pages[] = {
    {Page::Level, "LEVEL", "ZERO", Action::Reset}, {Page::History, "HISTORY"}};
Screen screen({.width = 240, .height = 240, .pages = pages});
const espp::lcars::Status status{.badge = "LIVE", .message = "READY"};

void draw(const espp::render2d::Canvas auto &canvas, int level) {
  screen.draw(canvas, status, [level](Page page, const auto &body, auto bounds, auto theme) {
    if (page == Page::Level)
      espp::render2d::widgets::Label{.at = {bounds.x + 8, bounds.y + 8}}.readout(
          body, level, "%", theme.text);
  });
}
```

Use `press(Key::Next)` for a debounced key or `tap(x, y, status)` for a touch.
Both navigate in page order and wrap. Check the returned optional action, then
verify live conditions before acting. Pass the same status to input and drawing.
Use `hit_test` and `Status::pressed` to highlight a pending press. With
`navigation = false` the arrows disappear and physical navigation still works.

The C++ display borrows the page table and its strings. Keep them stable and check
`is_valid()`. Sizes start at 192 × 128. Fixed-height bands and buttons leave
extra room for content on larger panels. The two numbers on the left show the current page and total page
count when space permits. Condensed labels use `kPanelFont`, derived from render2d's
small bitmap font. Use printable ASCII for page and status text. Each unsupported
byte draws as a space, so spell out units such as `deg C` or `uA`. Labels that
still overflow in the small font end in `..`. The moving rail marker appears
on displays at least 168 pixels high when you set `Status::tick`.

For a precomposed picture, draw the content first
and call `draw_frame` to add the controls.

- [Scanner](example) draws each strip directly with a Raster.
- [Console](console_example) records the whole frame once with a RendererCanvas.
- [ESP32-S3-BOX and ESP32-S3-BOX-3](box_example) adds touchscreen navigation, four animated
  instruments and a repeatable LCD benchmark with dirty regions.
- [Python](../../python/lcars_example.py) uses the same renderer, with string IDs
  and owned labels. Page fields are read-only. Set colors with keyword arguments
  such as `lcars.Theme(header=0xf800)` and update `status.tick` between frames.
  Run `python python/lcars_test.py` against the installed package.
- [Host tests](test) run under CTest as `lcars_host_test`.
