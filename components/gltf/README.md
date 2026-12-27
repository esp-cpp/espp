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
- **`draw()`** puts all of it into a picture. `parts()` are the pieces that look the same all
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
  Where a material is not opaque, what is less than half so is a hole, or less than its
  `alphaCutoff`.
- **Pictures** can be in the file or beside it. PNG is read by the [`png`](../png) component. For
  others, such as JPEG, WebP, or a PNG that is interlaced, give it a function
  (`Config::decode_picture`).
- **Colors** are those of the material, or of each vertex where there is no texture. The file gives
  them as amounts of light, and they become what a display takes.
- **`KHR_materials_unlit`**, `KHR_texture_transform` and `KHR_mesh_quantization` are known.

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

`load_file()` needs as much more as the file has while it reads it. Reading takes 2 to 3 KB of stack.
**Flash:** 57 KB with `png`.

It uses [cgltf](https://github.com/jkuhlmann/cgltf) (MIT) for the text of the file, with
[fixes](https://github.com/esp-cpp/cgltf/tree/espp) for when there is no memory left and for
characters like emoji in names.

## Python

The `espp` package has it in `espp.gltf`, to look at a model before it is on a board.
[`render_model.py`](../../python/render_model.py) draws one into a PNG file with the code that runs
on a microcontroller, and tells what was left out and what it takes:

```console
python render_model.py model.glb --texture 64 --size 320x240
```

## Example

The [example](./example) reads a rocket that is a part of the program, tells what is in it, and
prints a picture of it as text, so that it runs on any board.
