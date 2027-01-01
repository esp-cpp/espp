# Render2D Component

[![Badge](https://components.espressif.com/components/espp/render2d/badge.svg)](https://components.espressif.com/components/espp/render2d)

The `render2d` component draws 2D scenes for games and moving pictures, on any display: images that turn
and grow, tile maps, shapes with smooth edges, and text. It needs no frame buffer and no external memory. The
picture is made in strips of a few lines that fit into a microcontroller's internal memory, and it tells in
which of them nothing has changed, so that those need neither be made nor sent.

![A windmill, a rocket and a ball on a meadow](./example/picture.png)

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Render2D Component](#render2d-component)
  - [A picture](#a-picture)
  - [What there is to draw](#what-there-is-to-draw)
  - [Images with a palette](#images-with-a-palette)
  - [Fonts](#fonts)
  - [Where it is](#where-it-is)
  - [On a display](#on-a-display)
  - [Drawing directly into a strip](#drawing-directly-into-a-strip)
  - [Widgets with smooth edges](#widgets-with-smooth-edges)
  - [Over a 3D picture](#over-a-3d-picture)
  - [On two cores](#on-two-cores)
  - [What it costs](#what-it-costs)
  - [What it does not do](#what-it-does-not-do)
  - [Scene Lab](#scene-lab)
  - [Python](#python)
  - [Example](#example)

<!-- markdown-toc end -->

## A picture

```cpp
using namespace espp::render2d;
Renderer renderer({.width = 320, .height = 240, .strip_height = 24});
std::vector<uint16_t> pixels(renderer.strip_pixels());

renderer.begin();
renderer.draw(meadow);                                                  // a tile map
renderer.draw(rocket, frame_at(Vector(200, 70), angle), {.scale = 2});  // an image
renderer.draw(espp::collision::Ball2<float>{.radius = 11}, frame_at(ball), {.color = rgb565(230, 80, 60)});
renderer.draw_text("SCORE 100", Vector(8, 8), {.color = 0xffff}, 2);
for (size_t strip = 0; strip < renderer.strips(); strip++) {
  renderer.render(strip, pixels);
  // send `pixels` to the display: renderer.lines(strip) lines from renderer.first_line(strip) on.
  // (One that is still being sent to after that takes a second buffer: see "On a display")
}
```

- **`begin()`** takes the `Camera`. Without one the world is the picture: one unit is one pixel, x goes
  to the right and y down from the top left corner.
- **`draw()`** puts a thing into the picture. What is drawn later covers what was drawn before.
- **`render()`** makes one strip, in RGB565 with the low byte first. For a display that wants the high one
  first, as most on SPI do, there is `swap_bytes()` in the [`dirty_regions`](../dirty_regions) component.

A renderer allocates when it is made and never again. It has room for as many things as its `Config` says.
What does not fit is left out, and `counts()` tells.

## What there is to draw

- **`Image`**: a picture of any size, RGB565 or with [a palette](#images-with-a-palette), such as a
  `constexpr` array in flash. One color can be left out. `part()` is one of many on a sheet. A `Sprite` says
  how it is drawn: scaled, flipped, half transparent.
- **`TileMap`**: a large picture made of small ones, for the ground of a game. The map has one byte for
  each tile. It can go on for ever each way, and several of them can lie over each other.
- **Shapes** of the [`collision`](../collision) component: `Ball2`, `Capsule2`, `Box2` and `Hull2`, a polygon
  of up to 16 points without hollows, each with a radius that makes its corners round and is added to its size. Their edges are smooth, also when they move by less than a
  pixel. `draw_line()` draws a line of any width. (Whole numbers are between two pixels: a line
  that is 1 wide is sharp along y = 10.5, and half in each of two rows along y = 10.) With `Paint::outline` it is
  only a line along the edge of a shape, on its inner side.
- **Rings and polylines**, whose edges are smooth as well. An `Arc` is a ring or a disk, or the part of one between two
  angles, such as for a gauge. `draw_polyline()` draws lines through any number of points as one thing: a signal, or
  the outline of something with hollows.
- **`draw_gradient()`** for a sky or a panel: from one color at its top to another one at its bottom.
- **Text** in a small font of 6 x 8 pixels with all of ASCII, 1, 2, 3 or more times as large, or in
  [larger ones with smooth edges](#fonts).

## Images with a palette

The pixels of an image can be the numbers of colors in a `Palette`. They take a half of the memory with 8 bits
for each, which can say 256 colors, and a quarter with 4 bits and 16 colors:

```cpp
// A bottle of 8 x 8 pixels, two in a byte, the left one in its upper half: 32 bytes, and not 128
constexpr std::array<uint8_t, 32> kBottle{0x00, 0x03, 0x30, 0x00,  //
                                          0x00, 0x02, 0x20, 0x00,  //
                                          0x00, 0x20, 0x02, 0x00,  //
                                          0x02, 0x00, 0x00, 0x20,  //
                                          0x21, 0x14, 0x11, 0x12,  //
                                          0x21, 0x41, 0x11, 0x12,  //
                                          0x21, 0x11, 0x11, 0x12,  //
                                          0x02, 0x22, 0x22, 0x20};
// nothing, what is in it, glass, cork and a shine
constexpr uint16_t kGlass = rgb565(170, 200, 210), kCork = rgb565(170, 110, 60);
constexpr std::array<uint16_t, 16> kRed{0, rgb565(220, 50, 60), kGlass, kCork, 0xffff},
    kGreen{0, rgb565(60, 180, 80), kGlass, kCork, 0xffff};
constexpr std::array<uint8_t, 1> kFirstIsClear{0};

Image bottle{.width = 8,
             .height = 8,
             .indices = kBottle.data(),
             .bits = 4,
             .palette = {.colors = kRed, .opacity = kFirstIsClear}};
renderer.draw(bottle, frame_at(Vector(60, 100)), {.scale = 8});
bottle.palette.colors = kGreen; // the same one with something else in it
renderer.draw(bottle, frame_at(Vector(140, 100)), {.scale = 8});
```

- **As many colors as the bits can say:** 256, or 16 with 4 bits. With fewer the image is not drawn, as an
  index could be of one that there is not. Those that no pixel has can be anything.
- **Each color can be more or less transparent,** for glass, smoke or a soft edge. `opacity` says it for the
  first of them, from 0 to 255, and those after them are opaque. An image takes less time without it.
- **Other colors** need no other pixels. They can be in another palette, or be written into the same one:
  `has_changed()` looks at them. So all that has one flashes, or it gets dark, or water flows. Write them
  before `begin()`, and not between `draw()` and the last `render()` of a picture.
- **Up to 8 palettes** in a picture take next to no time to look at. With more than that by turns it may look
  at all of the colors for each image, which takes some 10 μs for 256 of them.

## Fonts

![All fonts](./fonts.png)

A text is written with `kSmallFont` if nothing else is said. It has hard edges, takes the least time, and is
written 2 or 3 times as large for a title. `render2d_fonts.hpp` has more, whose edges are smooth and whose letters
are not all as wide. Only those that a program uses are in its flash:

| Font | Height of a line | Letters | Flash |
|---|---|---|---|
| `kSmallFont` | 8 pixels | ASCII | 0.8 KB |
| `kFont16` | 16 pixels | ASCII and ° ± ² ³ µ · × ÷ Ω – ← ↑ → ↓ | 3.7 KB |
| `kFont24` | 24 pixels | the same | 6.0 KB |
| `kFont32` | 32 pixels | the same | 9.4 KB |
| `kDigits48` | 48 pixels | digits and + - . , : / % ° | 3.1 KB |

```cpp
#include "render2d_fonts.hpp"

renderer.draw_text("Motor 73 °C", Vector(10, 10), {.color = 0xffff}, 1, kFont32);
widgets::Label{.at = {160, 60}, .align = widgets::Align::Center, .font = kDigits48}.draw(canvas, "08:42");
const Vector room = kFont24.size_of("12.5 V"); // how wide and high it is, pixels
```

- **A text is UTF-8** with these fonts, so letters that are not ASCII can be written as they are. For one that a font has not
  it leaves some room. (`Config::max_letters` counts bytes, and those take 2 or 3.)
- **Digits are as wide as each other,** so a number does not move when it changes.
- **A `Raster` has only hard edges,** also with these fonts: it draws the pixels that are covered by a half or more.
  `text()` takes 2 KB of flash in a program for each kind of callback that it has a `Raster` with, whatever the font.

[`make_font.py`](./python/make_font.py) makes one of any size from 12 to 200 pixels, with the letters that you want. It needs only Python, and
its letters are drawn for espp, so they have its license:

```sh
python make_font.py --height 20 --name kFont20 --output font20.hpp
python make_font.py --height 64 --letters 0123456789: --name kClock --output clock.hpp
python make_font.py --height 24 --add äöüÄÖÜß --name kGerman --output german.hpp
python make_font.py --height 24 --bits 1 --name kHard24 --output hard24.hpp
```

Besides ASCII and the signs above it has the letters with accents of languages such as German, French (but not æ and
œ), Spanish (with ¿ and ¡), Italian, Portuguese and Swedish. It says so if there is one that it has not.

With `--bits 1` the edges are hard, as those of the small font. It takes about a third less flash, and 100 letters 0.1 to 0.4 ms
less. `--weight` says how wide the strokes are, and `--png` writes a picture of all letters.

For letters from elsewhere fill a `Font` yourself: see `Font` and `Glyph` in
[`render2d_types.hpp`](./include/render2d_types.hpp).

## Where it is

The `Frame` of a thing is the one that `collision` uses, so what is seen is what collides. `frame_at()` makes
one of a place and an angle. As y is down, a
turn is clockwise. The frame of an image is at its middle.

A `Camera` moves, zooms and turns all of it: the place `at` in the world is at the place `on` in the
picture. This follows a player, who stays in the middle:

```cpp
renderer.begin({.at = player, .on = Vector(160, 120), .zoom = 1.5f});
// ... draw the world, and then what stays where it is on the picture:
renderer.look({});
renderer.draw_text("SCORE 100", Vector(8, 8), {.color = 0xffff}, 2);
```

`to_world()` tells which place in the world is at one in the picture, such as where it is touched, and
`to_picture()` the other way round.

`clip()` leaves out all that is not in a rectangle of the picture, such as for a list that scrolls. It is for what is
drawn after it, until the next `begin()`:

```cpp
const Rect before = renderer.clip();
renderer.clip({20, 40, 120, 160});
// ... draw the list
renderer.clip(before);
```

## On a display

The bus to a display often takes longer than all of the drawing: 31 ms for 320 x 240 pixels on SPI at
40 MHz. But often only a few things move. `has_changed()` tells whether anything in a strip is not as it
was, without drawing it, and `DirtyRegions` of the [`dirty_regions`](../dirty_regions) component finds which part
of it has to be sent:

```cpp
espp::DirtyRegions dirty({.width = 320, .height = 240, .strip_height = 24, .swap_bytes = true});
uint16_t *buffers[2]; // each heap_caps_aligned_alloc(16, renderer.strip_pixels() * 2,
                      //                              MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)
size_t next = 0;      // these go on from one picture to the next

// for each picture, after begin() and draw():
for (size_t strip = 0; strip < renderer.strips(); strip++) {
  if (!renderer.has_changed(strip))
    continue;
  const std::span<uint16_t> pixels(buffers[next], renderer.strip_pixels());
  renderer.render(strip, pixels);
  const auto regions = dirty.take(strip, pixels);
  for (const auto &region : regions)
    board.write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                          region.y + region.height - 1, region.bytes(), 0);
  if (!regions.empty())
    next ^= 1; // this buffer is on its way to the display now
}
```

- **Two buffers**, as `write_lcd_lines()` returns while the last region is still being sent. With one, the next
  strip would be drawn over it.
- **In internal memory.** A `std::vector` of more than 16 KB may be in external memory, which is slower.
- **`forget()`** when the pixels of an image have changed, or its indices, or the numbers of a tile map:
  `has_changed()` compares what `draw()` was told, and the colors of palettes. When something else has drawn on the display, or it was off, call that of the
  renderer **and** that of the `DirtyRegions`.

(`dirty_regions` is a component of its own: add `espp/dirty_regions` to your project for it.)

## Drawing directly into a strip

A [Raster](include/render2d_raster.hpp) draws into a strip of pixels in call order.
The callback takes the first column, row, number of pixels and color of a horizontal run.
The coordinates are absolute. Only runs inside the clip are sent. The color may also be a
palette index, except for `gradient()`, which blends RGB565.

[Widgets](include/render2d_widgets.hpp) and [instruments](include/render2d_instruments.hpp)
take a C++20 `Canvas`. Use the same canvas for shapes and text. Here the charge readout
stays centered as the number of digits changes. Call this once for each eight-row strip.

```cpp
#include <algorithm>
#include <span>

#include "render2d_widgets.hpp"

void draw_strip(std::span<uint16_t, 320 * 8> pixels, int first, int charge) {
  using namespace espp::render2d;
  Raster canvas(Rect{0, first, 320, 8}, [&](int x, int y, int count, uint16_t color) {
    std::fill_n(pixels.data() + (y - first) * 320 + x, count, color);
  });
  constexpr widgets::Theme theme{};
  canvas.fill({0, first, 320, 8}, 0);
  widgets::Ring{.center = {64, 100}, .radius = 34, .width = 6}.draw(canvas, charge / 100.f, theme);
  widgets::Label{.at = {64, 92}, .align = widgets::Align::Center, .scale = 2}
      .readout(canvas, charge, "%", theme.text);
}
```

Angles increase clockwise from the right, in radians. A compass takes its heading from
north. `Segments::draw()` and `Heatmap::draw()` return false if their cells do not fit.
`spectrum()` keeps the peak when several bins share a column. It returns false for an
empty plot or a missing data set. A valid plot outside the strip returns true.

Direct writes bypass `Renderer::has_changed()`. To skip unchanged pixels, pass the
completed strip to [dirty_regions](../dirty_regions).

## Widgets with smooth edges

A [RendererCanvas](include/render2d_canvas.hpp) is a `Canvas` too, and draws with a `Renderer`. The same widgets get
smooth edges, and they are things of the picture like all others: what is drawn before them is behind them, and
`has_changed()` knows of them.

![Charge and signal, with smooth edges](./widgets_example/smooth.png)

```cpp
#include "render2d_canvas.hpp"
#include "render2d_widgets.hpp"

renderer.begin();
renderer.draw(meadow);
const RendererCanvas canvas(renderer);
widgets::Ring{.center = {64, 100}, .radius = 34, .width = 6}.draw(canvas, charge / 100.f, theme);
widgets::Label{.at = {64, 92}, .align = widgets::Align::Center, .scale = 2}.readout(canvas, charge, "%");
// ... and then render() the strips that have changed, as "On a display" shows
```

- **Once for a picture,** and not once for each strip as with a `Raster`.
- **In the same place:** all that is upright, and text, has the same pixels as with a `Raster`. Only the edges of what
  is round or slanted are others.
- **Room for more things:** each rectangle, line, ring and text is one. The picture above has 38 of them, and that of
  the [instruments example](./instruments_example) 132. `counts().left_out` tells when `Config::max_things` is too small.
- **Colors are RGB565.** Give it an opacity to have all of it half transparent: `RendererCanvas(renderer, 0.5f)`.
  Where two of its things lie over each other, such as the lines of a cross, there is more of the color.
- **With a camera** it draws in the world, such as a gauge that goes with a player. Text stays upright and as large as
  it is, and centered on its place if it is so aligned. Keep the camera on whole pixels, or cells that are side by side,
  such as those of a heat map, have a fine line between them: each has a smooth edge of its own.

Which one to take? A `Raster` needs no memory, and is quicker when all of the picture is made anew. It is also the one
for a chip without a unit for floating point, such as an ESP32-C3. With a `Renderer` it looks better, and only strips
in which something changes are made.

## Over a 3D picture

With `Config::background` set to `std::nullopt` a strip is drawn over what is in it: such as one that
[`render3d`](../render3d) has made, for a score or buttons. Give both the same size and `strip_height`, render the
strip with one and then with the other, and turn the bytes round only after that. Do that for each strip of which
`has_changed()` of either says so, as neither knows of the other.

## On two cores

Two tasks, one on each core, can take one strip after another until there are none left, each with buffers
of its own. `begin()`, `look()` and `draw()` are for one task, and both have to be done with one picture before
the next begins.

## What it costs

**Time**, on one core of an ESP32-S3 at 240 MHz, for a picture of 320 x 240 in which all strips are made:

| What there is to see | time |
|---|---|
| a tile map all over the picture, tiles of 16 x 16 | 3.6 ms |
| the same, turned or zoomed | 9.3 ms |
| 100 images of 32 x 32, of which one color is left out | 3.3 ms |
| the same, turned | 11.2 ms |
| 100 balls of 16 x 16 | 4.9 ms |
| 100 boxes of 30 x 20, turned | 18.2 ms |
| a text of 100 letters | 0.5 ms |
| the same in `kFont16`, `kFont24` or `kFont32` | 1.0, 1.4 or 2.2 ms |
| 10 rings that are 80 wide, with a line of 6 | 3.4 ms |
| 10 polylines of 160 points, up and down by 70 | 18.3 ms |
| 10 panels of 100 x 60 with round corners | 1.7 ms |
| 100 upright rectangles of 30 x 20, on whole pixels | 1.6 ms |
| the picture above | 4.3 ms |

And what a palette adds to that:

| What there is to see | RGB565 | 8 bits | 4 bits |
|---|---|---|---|
| a tile map all over the picture, tiles of 16 x 16 | 3.6 ms | 4.7 ms | 5.6 ms |
| the same, turned or zoomed | 9.3 ms | 9.6 ms | 11.2 ms |
| 100 images of 32 x 32 | 2.2 ms | 3.8 ms | 4.7 ms |
| the same, and one color is left out | 3.3 ms | 6.2 ms | 6.6 ms |
| and turned as well | 11.2 ms | 15.6 ms | 18.1 ms |

And the same widgets on both canvases, 320 x 176 pixels in strips of 24 lines:

| What there is to see | `Raster` | `RendererCanvas` | when only the ring changes | when nothing does |
|---|---|---|---|---|
| the [widgets example](./widgets_example) | 3.2 ms | 4.8 ms | 4.0 ms | 1.3 ms |
| the [instruments example](./instruments_example) | 3.5 ms | 5.7 ms | | 1.5 ms |

A tile map that covers everything needs no background: `std::nullopt` saves 0.2 ms. Images and tile maps that
are upright take only whole numbers for each pixel. Turned ones and the edges of shapes take some floating
point for each line, so they are slower on a chip without a unit for that, such as an ESP32-C3.

**Memory:** the buffer of a strip, 15 KB with 24 lines, a second one to have one on its way to the display,
and 112 bytes for each thing there is room for (`Config::max_things`). `render()` takes 2 KB of stack.
**Flash:** 33 KB, with the small font, and 2 KB more for each of `Arc` and `draw_polyline()` in a program that has them.

## What it does not do

- **Images are not smoothed.** Turned or scaled, each pixel shows the one that is there, and their rim has
  steps. Shapes have smooth edges. For a ground take a tile map and not many images side by side: when they are
  turned or zoomed a pixel or a line of them may be missing between two now and then.
- **Text is always upright,** and in one size of a font or a multiple of it.
- **It loads no files.** The [`png`](../png) component reads pictures.
- **Only RGB565,** and what is half transparent has 32 steps.

## Scene Lab

In the browser the [Scene Lab](https://esp-cpp.github.io/espp/apps/scene_lab.html) (its tab "2D") draws with this
component, compiled to WebAssembly. Play on the table of the [pinball example](./pinball_example), or put a scene
together of images, shapes, texts and tiles, drag, turn and zoom it, and copy the C++ that draws the same picture. It
marks the parts of each picture that have to be sent to the display, and tells how long that takes.

It also turns pictures (PNG, JPEG, WebP) into an `Image`, as a header file for a program: up to 1024 pixels wide and
high, with 65,536 colors, or with a palette of the 256 or 16 that do best for it. With a palette they can have soft edges.

## Python

The `espp` package has it in `espp.render2d`. It is the same code, so one can see what a display will show
before there is one. (Only a pixel here and there may be another, as numbers are not rounded quite the same
everywhere.)

```python
from espp import collision, png, render2d

with open("rocket.png", "rb") as file:
    rocket = render2d.Image(*png.decode(file.read()), holes=True)

renderer = render2d.Renderer(320, 240)
renderer.begin()
renderer.draw(rocket, collision.Frame2f((200, 70), yaw=0.4), scale=2)
renderer.draw(collision.Ball2f(radius=11), collision.Frame2f((90, 120)), color=render2d.rgb565(230, 80, 60))
renderer.draw_text("SCORE 100", (8, 8), size=2)
with open("picture.ppm", "wb") as file:
    file.write(b"P6 320 240 255\n" + renderer.picture())
```

- **`Image`** takes pixels of four bytes, as `png.decode()` gives them. With `holes=True` those that are less
  than half opaque are left out. With `palette=` they are the numbers of its colors, which have four bytes each
  (there can be fewer than its bits can say), and `with_palette()` is the same image in other colors.
- **`picture()`** gives all of it with a byte for each color, and `render()` one strip as a microcontroller has it.
- **Over a 3D picture:** make the renderer with `background=None`, and give `picture()` or `render()` that of a
  `render3d.Renderer`.
- **`Arc`**, `draw_polyline()`, `draw_gradient()`, `clip()` and `outline=` are there as well. The widgets and
  instruments are only in C++.
- **`font=`** takes `font16`, `font24`, `font32` or `digits48`. A `Font` of your own has letters that are all as wide, up to 8 pixels.
- **`has_changed()`** works as above. Keep the images, maps and fonts that you draw again and do not make
  them anew for each picture, or all strips count as changed.

## Example

The [example](./example) draws the scene above, tells how long that takes, and prints the picture as text, so that
it runs on any board.

The [pinball example](./pinball_example) is a game on an ESP32-S3-BOX, at 250 pictures a second:

![A game of pinball](./pinball_example/pinball.webp)

The [widgets example](./widgets_example) draws a meter, an aligned readout and a sparkline, with a `Raster` and with
a `Renderer`.

![Charge and signal](./widgets_example/picture.png)

The [instruments example](./instruments_example) adds a radar sweep, a scope, a spectrum and a heat map.

![Instrument dashboard](./instruments_example/dashboard.gif)
