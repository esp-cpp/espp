# glTF Component

[![Badge](https://components.espressif.com/components/espp/gltf/badge.svg)](https://components.espressif.com/components/espp/gltf)

The `gltf` component reads 3D models from glTF 2.0 files (`.glb` and `.gltf`), which most
programs for 3D models write, and makes of them what the [`render3d`](../render3d)
component draws.

![The model of the example](./example/picture.png)

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [glTF Component](#gltf-component)
  - [A model](#a-model)
  - [What becomes of it](#what-becomes-of-it)
  - [What can be seen through](#what-can-be-seen-through)
  - [Textures with a palette](#textures-with-a-palette)
  - [What it does not read](#what-it-does-not-read)
  - [What it costs](#what-it-costs)
  - [Python](#python)
  - [Example](#example)

<!-- markdown-toc end -->

## A model

```cpp
espp::gltf::Model rocket;
if (rocket.load(file, {.largest_texture = 64, .to_middle = true}) != espp::gltf::Result::Good)
  return; // `file` is the bytes of it, which can be in flash

renderer.begin(camera);
rocket.draw(renderer, frame);
```

- **`load()`** takes a file that is in memory, or a part of the program (`EMBED_FILES`), and
  **`load_file()`** one from a file system: flash, an SD card. The file is not needed any more then.
- **`draw()`** puts all of it into a picture, and `draw_shadow()` its shadow on a floor. `parts()` are the pieces that look the same all
  over, each with its `render3d::Mesh`, `render3d::Material` and the name of its node, for when
  you want to draw only some, or in another color.
- **`center()`** and **`half()`** tell where it is and how large, and `counts()` what there was in
  it. `Config::scale` and `Config::to_middle` change that.

The model holds everything, so it has to be there as long as it is drawn. It can be moved.

What it is given can be anything: a damaged file is told as one, and does no harm. Nor does a model
that is too large for the memory: that is `Result::NoMemory`, and `Config::most_bytes` says how much
it may take at all.

## What becomes of it

- **Shapes** are put to the places that their nodes have in the scene, so a model of many pieces
  comes out as one. Those without normals are flat at each triangle, as the format has it, or
  round, if they have more than 21845 of them.
- **Textures** become ones of a power of two pixels each way, and no more than
  `Config::largest_texture`, by the mean of the pixels. 64 or 128 is plenty on a small display.
  With `Config::texture_bits` of 8 or 4 [each has a palette](#textures-with-a-palette).
  Where a material has an `alphaMode` of `MASK`, what is less opaque than its `alphaCutoff` is a hole.
- **Glass, smoke and glows**, which have an `alphaMode` of `BLEND`, [can be seen through](#what-can-be-seen-through).
- **Pictures** can be in the file or beside it. PNG is read by the [`png`](../png) component. For
  others, such as JPEG, WebP, or a PNG that is interlaced, give it a function
  (`Config::decode_picture`).
- **Colors** are those of the material, or of each vertex where there is no texture. The file gives
  them as amounts of light, and they become what a display takes.
- **`KHR_materials_unlit`**, `KHR_texture_transform` and `KHR_mesh_quantization` are known.

## What can be seen through

A material with an `alphaMode` of `BLEND` is drawn with `render3d::Blend::Mix`, and `Material::opacity` is how opaque its
color is in the file. [Such things](../render3d#glass-smoke-and-fire) are drawn after all others, the furthest first, and hide
nothing. Where its picture is there only in part, as a pane in a frame or a glow is, each color of the texture has an opacity of
its own. Only a palette can have that, so such a texture has one of 256 colors also with 16 `texture_bits`, and of 16 with 4.

![A car with windows, a lamp, smoke, footprints in the snow, a block of ice and a tree](./pictures/glass.png)

Many files say `BLEND` of what hides what is behind it, and that stays so, as it is right from every side then, and drawn in
half the time:

- **What is cut out:** leaves, a fence, letters. Only the edges of its picture are there in part, and they are steep: from one
  pixel to the next there is a lot more of it or less. Such a thing has holes where its picture is less than half there.
- **The body of a car,** of which only the windows are glass. Each triangle is looked at, and those with no glass on them
  become a part of their own. (The edges of what is solid are no glass. But hair or rough water is, where the same picture has glass.)

So glass is what is there in part over at least 6 pixels of the texture each way (or an eighth of one that is smaller than 48), and
gets more or less by no more than a tenth from one to the next. Or nearly all of the picture is there only in part, however rough
it is, as frosted glass is. For small windows take a `largest_texture` in which they are as large.

If you want it another way, draw the parts yourself:

```cpp
for (const auto &part : model.parts()) {
  render3d::Material look = part.material;
  look.blend = render3d::Blend::Cover; // nothing can be seen through: what is less than half there is a hole
  renderer.draw(part.mesh, frame, look);
}
```

## Textures with a palette

Textures are most of what a model takes. `Config::texture_bits` makes them smaller, by a palette for each, of the
colors that do best for it:

```cpp
model.load(file, {.largest_texture = 128, .texture_bits = 8});
```

| `texture_bits` | a texture of 128 x 128 | what it looks like |
|---|---|---|
| 16 | 32 KB | as it is |
| 8, for up to 256 colors | 16.5 KB | the same, or next to it |
| 4, for up to 16 colors | 8 KB | mostly good, but what goes evenly from one color to another gets steps, and a small spot may lose its color |

A texture that has no more colors than that stays as it is, and one for which fewer bits do as well has fewer.
[What that means for drawing](../render3d#what-it-costs) is little.

It takes 10 to 20 ms more to load one of 128 x 128. To find its colors takes 12 KB and 4 bytes for each of them, and then
the new pixels are beside the old ones for a moment. For most textures of 128 x 128 that is no more than what it takes to
decode the picture. A larger one, or one with very many colors, can need more memory for that than with 16 bits. For one that
can be seen through in part it is up to 5 bytes for each pixel, and less where pixels beside each other are the same. One of
64 x 64 takes 10 to 30 ms more then.

## What it does not read

- **Skins, animations and morph targets.** To move the parts of something make them models of
  their own.
- **What is packed** by Draco or meshopt: export without compression.
- Shine, bumps and other textures than that of the color, lights and cameras.
- A texture always repeats beyond its edges, also where the file says that it should not.
- The colors of vertices where there is a texture, and how opaque they are.
- Lines and points, pieces with more than 65536 vertices (on a computer 16 million), and ones with
  sparse accessors are left out. `counts().left_out` says how many, also when nothing is left (`Result::Empty`).

The [Scene Lab](https://esp-cpp.github.io/espp/apps/scene_lab.html) in the browser shows what is left
of a model on a small display, and how much memory it takes.

## What it costs

Measured on an ESP32-S3-BOX-3 at 240 MHz, built with `-O2`:

| Model | File | Triangles | Textures | Time | Memory | At the most meanwhile |
|---|---|---|---|---|---|---|
| the rocket of the example | 12 KB | 344 | 1 of 64 x 64 | 8 ms | 22 KB | 41 KB |
| a room full of furniture | 69 KB | 972 | 1 of 128 x 128 | 25 ms | 97 KB | 101 KB |
| a figure | 35 KB | 352 | 3, made to be 64 x 64 | 44 ms | 52 KB | 80 KB |
| a more detailed one | 174 KB | 628 | 10, made to be 64 x 64 | 0.4 s | 130 KB | 204 KB |
| the same | 174 KB | 628 | 10 of 256 x 256 | 0.3 s | 1327 KB | 1394 KB |
| the same, with palettes of 256 colors | 174 KB | 628 | 10 of 256 x 256 | 0.8 s | 367 KB | 537 KB |

`load_file()` needs as much more as the file has while it reads it. Reading takes 2 to 3 KB of stack.
**Flash:** 72 KB with `png`.

It uses [cgltf](https://github.com/jkuhlmann/cgltf) (MIT) for the text of the file, with
[fixes](https://github.com/esp-cpp/cgltf/tree/espp) for when there is no memory left and for
characters like emoji in names.

## Python

The `espp` package has it in `espp.gltf`, to look at a model before it is on a board.
[`render_model.py`](../../python/render_model.py) draws one into a PNG file with the code that runs
on a microcontroller, and tells what was left out and what it takes:

```console
python render_model.py model.glb --texture 64 --bits 8 --size 320x240
```

## Example

The [example](./example) reads a rocket that is a part of the program, tells what is in it, and
prints a picture of it as text, so that it runs on any board.
