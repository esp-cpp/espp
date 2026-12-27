# PNG Component

[![Badge](https://components.espressif.com/components/espp/png/badge.svg)](https://components.espressif.com/components/espp/png)

The `png` component decodes PNG pictures, one row after another. It holds no more of
the picture than two rows, so a large one can go to a display, or be made smaller,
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
  const auto result = espp::png::decode(file, [&](int y, std::span<const uint8_t> pixels) {
    // four bytes for each pixel of row y: red, green, blue, and how opaque it is
    for (size_t i = 0; i < pixels.size(); i += 4)
      picture.push_back(espp::png::to_rgb565(&pixels[i]));
    return true; // go on
  });
  if (result == espp::png::Result::Good)
    show(picture, info->width, info->height);
}
```

Whether a file is damaged shows at its end for certain, so what the rows were used for
counts only when the result is `Good`. What it is given can be anything: that does no harm.

## What it reads

- **All kinds of pixels:** grey, color, and with a palette, with 1 to 16 bits for each
  channel (of which it keeps 8), and with more or less transparent ones.
- **No interlaced ones,** which are rare. It says so (`Result::Unsupported`). A picture has
  up to 32767 pixels each way.
- It does not look at colors profiles, texts, and the checksums of the pieces, but at the one
  of the pixels.

## What it costs

@COSTS@

## Example

The [example](./example) decodes the picture above, which is a part of the program, tells
how long that takes, and prints it as text, so that it runs on any board.
