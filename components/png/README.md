# PNG Component

[![Badge](https://components.espressif.com/components/espp/png/badge.svg)](https://components.espressif.com/components/espp/png)

The `png` component decodes PNG pictures, one row after another. It holds no more of
the picture than a few rows, so a large one can go to a display, or be made smaller,
where there is no room for all of it. It needs no other library.

![The picture of the example](./example/main/island.png)

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [PNG Component](#png-component)
  - [A picture](#a-picture)
  - [What it reads](#what-it-reads)
  - [What it costs](#what-it-costs)
  - [Example](#example)

<!-- markdown-toc end -->

## A picture

```cpp
if (const auto info = espp::png::info(file)) { // the bytes of a file, which can be in flash
  std::vector<uint16_t> picture;
  const auto result = espp::png::decode(file, [&](int, std::span<const uint8_t> pixels) {
    // four bytes for each pixel of a row: red, green, blue, and how opaque it is
    for (size_t i = 0; i < pixels.size(); i += 4)
      picture.push_back(espp::png::to_rgb565(&pixels[i]));
    return true; // go on
  });
  if (result == espp::png::Result::Good)
    show(picture, info->width, info->height);
}
```

Whether a file is damaged may show only at its end, so what the rows were used for counts only
when the result is `Good`. What it is given can be anything: that does no harm, and nor does too
little memory (`Result::NoMemory`). A small file can have a very large picture in it, so where that
matters look at its `info()` first.

## What it reads

- **All kinds of pixels:** grey, color, and with a palette, with 1 to 16 bits for each
  channel (of which it keeps 8), and with more or less transparent ones.
- **No interlaced ones,** which are rare. It says so (`Result::Unsupported`). A picture has
  up to 32767 pixels each way.
- It does not look at color profiles, `gAMA` and texts: the pixels come out as they are in the
  file.

## What it costs

On an ESP32-S3-BOX-3 at 240 MHz, built with `-O2`, for pictures that are packed well:

| Picture | File | Time | Memory meanwhile |
|---|---|---|---|
| 128 x 48, 16 colors | 0.8 KB | 1.3 ms | 8 KB |
| 128 x 128, color | 3.4 KB | 6.4 ms | 38 KB |
| 256 x 256, 16 colors | 12 KB | 17 ms | 38 KB |

**Memory:** the 32 KB that the format looks back by (less for a picture that has less), 4 KB, and up
to 12 bytes for each pixel of a row. About 1 KB of stack. **Flash:** 10 KB.

## Example

The [example](./example) decodes the picture above, which is a part of the program, tells
how long that takes, and prints it as text, so that it runs on any board.
