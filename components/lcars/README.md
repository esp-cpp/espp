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
count when space permits. The moving rail marker appears on displays at least
168 pixels high when you set `Status::tick`.

### Choosing a font

The default `kPanelFont` uses printable ASCII. To use a proportional face for
the title, badge, tag, status and buttons, include `render2d_fonts.hpp` and
pass a font when you create the display.

```cpp
Screen instrument({.pages = pages, .font = espp::render2d::kFont16});
```

A 16-pixel font fits every band. The page numbers keep their compact lettering.
The display copies the font descriptor. Keep its glyph and pixel arrays alive
until rendering finishes. In Python, pass `font=render2d.font16` to
`lcars.Display`. The bindings keep the data alive.

Proportional labels can contain UTF-8 such as `23 °C` when the font has those
glyphs. A label that is too long is shown whole in the default lettering or in the
small ASCII font if it fits there. Otherwise it ends in `..` at a character boundary.
A font taller than the band falls back to these as well. Font choice leaves the body and touch
targets in the same places. Include `.`, `<` and `>` in a custom font. Missing
navigation arrows and truncation dots use built-in glyphs. Each label is a
single line. A newline shortens it at that point.

#### Supplying your own lettering

For a proportional C++ font based on render2d's strokes, run this from the
espp checkout and put the generated header on your application's include path.

```sh
python components/render2d/python/make_font.py --height 16 --weight 1.5 --bits 2 --name kBridge --output bridge.hpp
```

```cpp
#include "bridge.hpp"

// Use the Screen and pages from the example above.
Screen bridge({.pages = pages, .font = kBridge});
```

For a TrueType face, convert it to a `render2d::Font` at build time.
The [tricorder converter](https://github.com/esp-cpp/tricorder/blob/3c6fee430787e51818717d3384577d5367efc643/tools/make_antonio.py)
shows how to rasterize a TTF with Pillow, store each glyph's advance and
bearings, and pack rows at one or two bits per pixel. Adapt the face path,
character set and baseline to your font. Its arrays must stay alive while
rendering. Only the compiled tables are needed on the device.

For a fixed-width bitmap in either language, store one byte per row, top
to bottom, with the left pixel in bit 7. Put consecutive characters together.
For example, 95 printable ASCII characters starting at space, each 8 × 16,
take 1,520 bytes. In C++ use an array with static storage.

```cpp
constexpr espp::render2d::Font bitmap{.lines = rows, .width = 8, .height = 16, .first = ' '};
Screen console({.pages = pages, .font = bitmap});
```

Python accepts custom fixed-width bitmaps and the built-in proportional
fonts. The same bitmap bytes work directly in Python.

```python
from pathlib import Path
from espp import lcars, render2d

rows = Path("bridge-8x16.bin").read_bytes()
font = render2d.Font(8, 16, rows, first=" ")
panel = lcars.Display(320, 240, [lcars.Page("power", "POWER")], font=font)
```

This setting styles the frame. For content you draw yourself, pass the
same font separately to `widgets::Label` or Python's `renderer.draw_text`.
See [render2d fonts](../render2d/README.md#fonts) for glyph format details.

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
