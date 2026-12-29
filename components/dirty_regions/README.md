# Dirty Regions Component

[![Badge](https://components.espressif.com/components/espp/dirty_regions/badge.svg)](https://components.espressif.com/components/espp/dirty_regions)

Most of a picture is the same as in the last one, but sending it to a display again takes as long as
if it were new. The `dirty_regions` component finds the parts that have changed, so that only those are
sent. It needs no copy of the last picture and does not care what drew it: a game, an emulator, a
gauge.

![A room full of crates, and beside it what was sent for that picture](./picture.png)

*Left: a picture of the [crates example](../render3d/crates_example). Right: what was sent for it, 9 % of
the pixels.*

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Dirty Regions Component](#dirty-regions-component)
  - [Use it](#use-it)
  - [How it works](#how-it-works)
  - [What it costs](#what-it-costs)
  - [What it gains](#what-it-gains)
  - [Good to know](#good-to-know)
  - [Example](#example)

<!-- markdown-toc end -->

## Use it

Make the picture in strips of a few lines, as [`render3d`](../render3d) does, and give each one to
`take()`:

```cpp
espp::DirtyRegions dirty({.width = 320, .height = 240, .strip_height = 40, .swap_bytes = true});

for (size_t strip = 0; strip < dirty.strips(); strip++) {
  draw(strip, pixels); // 320 x 40 of them, RGB565
  for (const auto &region : dirty.take(strip, pixels))
    board.write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                          region.y + region.height - 1, region.bytes(), 0);
}
```

- **`take()`** moves the pixels of each region together, so that they can be sent as they are, and
  turns their bytes round for a display that wants the high one first (`Config::swap_bytes`). It does
  that in the strip itself, which is not a picture any more afterwards.
- **`find()`** only tells what has changed and leaves the pixels alone. That is for a picture in a
  frame buffer: give it the lines of one strip after another.
- **`forget()`** takes the next picture as all new, or a part of it: when something else has drawn on
  the display, or it was off.

With two buffers for the strips one can be on its way to the display while the next strip is drawn into
the other. Two tasks, one on each core, can use the same `DirtyRegions` at once for strips that are not
the same.

## How it works

Each strip is looked at in tiles of 16 x 8 pixels, and there is a checksum of 4 bytes for each of
them. Where it is not the same as the last time something has changed.

What has changed becomes a few rectangles, no more than 8 in a strip. Each one costs some time of its
own, for the commands that tell the display where it goes. So two that are near each other go as one, if
that adds no more than `Config::region_cost` pixels. The default of 1500 was the fastest for a display on
SPI at 40 MHz. With a faster bus or a larger picture another one may be better.

## What it costs

- **Time**, on an ESP32-S3 at 240 MHz: 0.45 ms to look at 320 x 240 pixels, with its vector
  instructions. The same without them takes 1.4 ms. Moving pixels together takes about 0.1 ms for 5000
  of them.
- **Memory:** 4 bytes for each tile, 2.4 KB for 320 x 240, taken when it is made. `take()` needs about 1 KB of
  stack.
- **Flash:** 5 KB.

## What it gains

On an ESP32-S3-BOX, whose display is on SPI at 40 MHz, with both cores drawing:

| | all of it sent | only what changed |
|---|---|---|
| a ball, two flippers and a score, as in a small 2D game | 32.5 ms | 1.3 ms |
| the room above, tilted to and fro | 39.5 ms | 20.3 ms |

The room takes most of its 20 ms to simulate and to draw. (These are times from one picture to the next.) Where all of the picture moves, such as a
background that scrolls, there is nothing to gain.

## Good to know

- **A change can be missed**, but only by chance: 1 in 4 billion tiles that change has the checksum
  that it had before. It stays as it was on the display until it changes again. Where that matters call
  `forget()` now and then.
- **Pixels are RGB565**, 2 bytes each, and a picture has up to 2048 x 2048 of them.
- **Regions begin and end at multiples of** 16 columns, and of 8 lines from the first one of their
  strip, or at the edge of the picture. That suits displays that only take even places, if the lines of a
  strip are even too.
- **Not in an interrupt:** on an ESP32-S3 it uses the vector registers.

## Example

The [example](./example) finds what changes while a ball goes to and fro. It plays the display itself, so
it runs on any board. The [crates example](../render3d/crates_example) of `render3d` sends the regions to
the display of an ESP32-S3-BOX-3, from both cores.
