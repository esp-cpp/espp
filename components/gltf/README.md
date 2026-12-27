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

## What becomes of it

- **Shapes** are put to the places that their nodes have in the scene, so a model of many pieces
  comes out as one. Those without normals are flat at each triangle, as the format has it.
- **Textures** become ones of a power of two pixels each way, and no more than
  `Config::largest_texture`, by the mean of the pixels. 64 or 128 is plenty on a small display.
  What is less than half opaque is a hole.
- **Pictures** can be in the file or beside it. PNG is read by the [`png`](../png) component. For
  others, such as JPEG, give it a function (`Config::decode_picture`).
- **Colors** are those of the material, or of each vertex where there is no texture. The file gives
  them as amounts of light, and they become what a display takes.
- **`KHR_materials_unlit`**, `KHR_texture_transform` and `KHR_mesh_quantization` are known.

## What it does not read

- **Skins, animations and morph targets.** To move the parts of something make them models of
  their own.
- **What is packed** by Draco or meshopt: export without compression.
- Shine, bumps and other textures than that of the color, lights and cameras.
- Lines and points, and pieces with more than 65536 vertices, are left out: `counts().left_out`.

What it is given can be anything: a damaged file is told as one, and does no harm.

## What it costs

@COSTS@

It uses [cgltf](https://github.com/jkuhlmann/cgltf) for the text of the file.

## Example

The [example](./example) reads a rocket that is a part of the program, tells what is in it, and
prints a picture of it as text, so that it runs on any board.
