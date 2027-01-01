# Render3D Component

[![Badge](https://components.espressif.com/components/espp/render3d/badge.svg)](https://components.espressif.com/components/espp/render3d)

The `render3d` component is a small 3D renderer: things with textures, colors and
light, on any display. It needs no frame buffer and no external memory. The picture
is made in strips of a few lines that fit into a microcontroller's internal memory,
and each can go to the display as soon as it is done.

![A crate, a ball and a bar on a tiled floor](./example/picture.png)

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Render3D Component](#render3d-component)
  - [A picture](#a-picture)
  - [Things](#things)
  - [Light](#light)
  - [Glass, smoke and fire](#glass-smoke-and-fire)
  - [Sprites](#sprites)
  - [Shadows](#shadows)
  - [Fog](#fog)
  - [Where they are](#where-they-are)
  - [On a display](#on-a-display)
  - [On two cores](#on-two-cores)
  - [What it costs](#what-it-costs)
  - [On a computer](#on-a-computer)
  - [What it does not do](#what-it-does-not-do)
  - [Scene Lab](#scene-lab)
  - [Python](#python)
  - [Example](#example)

<!-- markdown-toc end -->

## A picture

```cpp
using namespace espp::render3d;
Renderer renderer({.width = 320, .height = 240, .strip_height = 40});
std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());

renderer.begin(Camera::looking(eye, target));
renderer.draw(crate_mesh, crate_frame, {.texture = &boards});
renderer.draw(ball_mesh, ball_frame, {.color = rgb565(230, 80, 60)});
for (size_t strip = 0; strip < renderer.strips(); strip++) {
  renderer.render(strip, pixels, depths);
  // send `pixels` to the display: renderer.lines(strip) lines from renderer.first_line(strip) on
}
```

- **`begin()`** takes the `Camera` (where it is, how wide it sees, how near and how far),
  the `Light` (a direction, and how bright it is where that does not reach), [lamps](#light) and [fog](#fog).
- **`draw()`** puts a thing into the picture. The order does not matter: what is nearer
  hides what is behind it, or [can be seen through](#glass-smoke-and-fire). What is out of view is left out at once.
- **`render()`** makes one strip, in RGB565. `Config::swap_bytes` gives the pixels the
  way that most displays on SPI want them. On a board with external memory take the buffers
  from internal memory (`MALLOC_CAP_INTERNAL`), where a `std::vector` as large may not be.

A renderer allocates when it is made and never again, or takes memory that you give it
(`memory_needed()`). It has room for as many vertices, triangles and things as its `Config`
says. What does not fit is left out, and `counts()` tells.

## Things

A `Mesh` is a list of `Vertex` and three of them for each triangle, counter-clockwise when
seen from outside. It only looks at them, so they can be `constexpr` arrays in flash. What
it looks like is its `Material`: a `Texture`, one color, or a color for each vertex
(`Mesh::colors`), lit or not.

- **Textures** are RGB565 and up to 256 x 256 pixels, a power of two each way. They repeat
  beyond their edges: one of 256 x 256 up to 15 times in one triangle, a smaller one more often.
  `Texture::transparent` is a color that is left out, for a leaf or a fence.
- **With a palette** a texture takes a half or a quarter of that memory: `Texture::indices` are the numbers of
  colors in `Texture::palette`, 8 bits each for 256 colors, or 4 for 16. Colors that are less than half opaque
  are left out. The same pixels can be used with other colors.
- **Only the front** of a triangle is drawn. For a sheet that is seen from both sides
  set `Material::two_sided`.

`render3d_shapes.hpp` makes simple ones: `make_box()`, `make_ball()`, `make_capsule()` and
`make_floor()`. `make_shape()` makes what a `Box`, a `Ball` or a `Capsule` of the
[`collision`](../collision) component looks like.

## Light

There is one `Light` from far away, such as the sun, and some from all round. Both can have a color. And there can
be any number of `Lamp`, each at a place, with a color and as far as it reaches:

```cpp
const std::array<Lamp, 2> lamps{
    {{.position = Vector(-1, 1, 0), .reach = 3, .color = rgb565(255, 60, 40)},
     {.position = fire, .reach = 2 + flicker, .color = rgb565(255, 160, 40), .brightness = 2}}};
renderer.begin(camera, {.direction = moon, .ambient = 0.3f, .color = rgb565(120, 140, 255)}, lamps);
```

![A dark room in which four balls glow](./crates_example/dark.png)

- **Small triangles near a lamp.** How bright something is is worked out at the vertices, and goes evenly from
  one to the next. A lamp over the middle of a large triangle is not seen on it. `make_floor()` takes `pieces` for that.
- **Up to 8 lamps for each thing** (`Renderer::kMostLamps`): the first ones that reach it. There can be many more in the
  scene, and those that do not reach a thing cost it next to nothing.
- **The lamps are looked at until the last `draw()`,** so they have to be there until then.
- **A lamp shines through walls,** as it throws no [shadows](#shadows). It cannot be seen itself: draw something there that
  is not `lit`.
- **Nothing gets brighter than its own color,** which is how it looks if it is not `lit`. So lamps are for the dark: where
  the light is full already they add nothing. A `brightness` of more than 1 makes a lamp shine further.

## Glass, smoke and fire

`Material::blend` says how a thing goes over what is behind it, and `Material::opacity` how much of its color there is:

```cpp
// a pane of glass, of which the far side is seen as well
renderer.draw(box, frame, {.color = rgb565(150, 210, 230), .two_sided = true, .blend = Blend::Mix, .opacity = 0.35f});
// a beam, which makes what is behind it brighter: where its texture is black there is nothing of it
renderer.draw(beam, frame, {.texture = &rays, .lit = false, .blend = Blend::Add});
```

- **`Blend::Mix`** is for what covers a part of what is behind it: glass, water, smoke. With an `opacity` of 1 it covers
  all, so a thing can fade in and out.
- **`Blend::Add`** is for what shines: fire, a beam, the glow round a lamp.
- **With a palette** each color can have an opacity of its own (`Palette::opacity`), for a soft edge. That takes the most
  time, and with 16 colors less than with 256. (Without a `blend` those that are less than half opaque are left out.)
- **The order is worked out for you:** such things are drawn after all others, the furthest first, whenever you draw them.
  A thing counts as far away as its middle is. So where two of them go through each other, or one is inside another one,
  the wrong one may be on top. Within a thing its far side comes first, so a closed one without hollows is always right.
  Of a sheet that lies in folds and is seen from both sides, make several things.
- **What lies on something is seen on it:** footprints in the snow, a sign on a wall, a puddle. Such a thing counts as 1/600 nearer
  than it is, so it need not be above what it lies on.
- **To make a thing brighter,** when it is touched or hit, draw it once more with `Blend::Add`, or with `lit = false`.
- **They hide nothing,** also not each other.

In the picture above one of the crates is of glass, and the glow round the balls is of four [sprites](#sprites) with a texture
of 16 colors.

## Sprites

A `Sprite` is a picture that always faces the camera: a spark, a puff of smoke, a tree. `draw_sprites()` puts any number of
them into the picture, which all have the same texture, or none:

```cpp
std::vector<Sprite> smoke;
for (const Puff &puff : puffs) // gets larger and thinner
  smoke.push_back({.position = puff.position, .width = puff.size, .height = puff.size, .turn = puff.turn,
                   .color = rgb565(160, 160, 160), .opacity = 1 - puff.age});
renderer.draw_sprites(smoke, {.texture = &soft_disc, .blend = Blend::Mix});
```

![A camp in the woods by day](./pictures/camp.png) ![and by night](./pictures/camp_night.png)

([`render3d_camp.py`](../../python/render3d_camp.py) draws these.)

- **`Sprite::color`** is its own one. The colors of a texture are times that one, so a white puff can be smoke of any color.
- **`Sprite::along`** makes it stand along a way in the world, and only turn round that to face the camera. Up is for a tree,
  which stays upright when you look down on it, and the way that a spark flies draws it out along that.
- **`Sprite::part`** is a part of the texture, for one that has several pictures, such as those of an explosion. With a width
  of less than 0 left is right.
- **They are lit from all sides,** as smoke is: all light counts, wherever it comes from.
- **Those of a call are one thing.** With `Blend::Mix` they go over each other in the right order, the furthest first by their
  middles, and of those that are as far away the last one is on top. But where some of them are in front of a pane of glass
  and others behind it, draw them with two calls.

## Shadows

`draw_shadow()` puts the shadow of a thing on something flat, away from the `Light`:

```cpp
renderer.draw(crate_mesh, crate_frame, {.texture = &boards});
renderer.draw_shadow(crate_mesh, crate_frame);                        // on the floor, where y is 0
renderer.draw_shadow(crate_mesh, crate_frame, {.on = Vector(0, 0, -2), .normal = Vector(0, 0, 1)}); // on a wall
```

- **Where several of them are on each other** it is no darker than one: as dark as the first that is drawn.
- **It ends where what it falls on does** if there is something in front of it there, as a wall is in front of what is beyond
  it. So with a shadow on the floor and one on the wall it goes on from the one to the other. But it is also seen beyond the edge of a table, in the air.
- **From behind** what it falls on none is seen.
- **It is a hair in front of that,** by 1/600 of how far away it is, so where a thing stands on the floor its shadow may lie
  over the lowest pixel of it.
- **On other things there is none.** A crate throws no shadow on the crate beside it, and what can be seen through is drawn over
  it.
- **It takes as many triangles as the thing.** A simpler mesh may do for it, as for a ball a disc that faces the light.
- **How dark it is** (`Shadow::opacity`) is up to you, as the renderer does not know how much light is left there. For a floor
  that is `lit` it is what falls on it from the `Light`, of all that does: about 1 - `ambient`.

## Fog

With a `Fog` things fade into its color the further away they are, by `begin()`:

```cpp
renderer.begin(camera, light, lamps, Fog{.color = rgb565(190, 205, 220), .from = 4, .to = 26});
```

- **Nothing nearer than `from` has any,** and from `to` on there is nothing else to be seen. What is beyond that is left out
  at once, so fog hides where a large world ends, and saves time.
- **Where nothing was drawn it is all fog.** With `background = false` it leaves that as it is, for a sky. (Then what is beyond
  the fog is still drawn, in its color, as it hides the sky.)
- **It is worked out for each pixel,** and for what can be seen through as well: a glow far away gets weaker in it.
- **Between the two** it has 32 steps, and it changes 16 times from one distance to twice as far. So with `from` and `to`
  close together its steps can be seen, and it may begin a little before `from` if both are in the same step.
- **At night** it is dark, and as blue as the light from all round.

## Where they are

The `Frame` of a thing is the one that `collision` uses: made from a position and a
`Quaternion`, and used for both, what is seen is what collides.

The world has no up of its own; `Camera::looking()` takes y to be up unless it is told
something else. A camera's own frame has x to the right in the picture, y down and z
ahead.

## On a display

With two buffers for the pixels one can be sent while the next strip is made in the
other. For a display on SPI they have to be in memory that DMA reaches:

```cpp
uint16_t *pixels[2]; // each heap_caps_malloc(renderer.strip_pixels() * 2, MALLOC_CAP_DMA)
size_t next = 0;     // goes on from one picture to the next
// for each picture, after begin() and draw():
for (size_t strip = 0; strip < renderer.strips(); strip++, next ^= 1) {
  uint16_t *to = pixels[next];
  renderer.render(strip, {to, renderer.strip_pixels()}, depths);
  const int y = renderer.first_line(strip), lines = renderer.lines(strip);
  board.write_lcd_lines(0, y, 319, y + lines - 1, reinterpret_cast<uint8_t *>(to), 0);
}
```

(`write_lcd_lines()` waits until the strip before is sent, and returns while this one is on
its way.)

Often only a part of the picture changes. `has_changed()` tells whether anything in a strip is not as it was, without
drawing it, so that all others need not be made. And in one that has changed the
[`dirty_regions`](../dirty_regions) component finds the part to send. The buffers take turns then only when something was sent:

```cpp
espp::DirtyRegions dirty({.width = 320, .height = 240, .strip_height = 40});
size_t next = 0; // these two go on from one picture to the next
// for each picture, after begin() and draw():
for (size_t strip = 0; strip < renderer.strips(); strip++) {
  if (!renderer.has_changed(strip))
    continue;
  const std::span<uint16_t> to(pixels[next], renderer.strip_pixels());
  renderer.render(strip, to, depths);
  const auto regions = dirty.take(strip, to);
  for (const auto &region : regions)
    board.write_lcd_lines(region.x, region.y, region.x + region.width - 1,
                          region.y + region.height - 1, region.bytes(), 0);
  if (!regions.empty())
    next ^= 1; // this one is on its way to the display now
}
```

Both have a `Config::swap_bytes`: set only one of them. That of `DirtyRegions` turns no more pixels round than
are sent.

- **It takes next to no time,** as it goes by what `draw()` was given, and not by pixels: where each thing is as the camera
  sees it, the light and the lamps that reach it, its material, and the colors of palettes. When the camera moves all strips
  have changed in which there is anything.
- **`forget()`** when anything else has changed: the vertices, triangles or colors of a mesh that stays at the same place in
  memory, or the pixels of a texture. Another one that is made where a former one was is such a case as well. When something else has drawn on the display, or it was off, call that of the renderer
  **and** that of the `DirtyRegions`.
- **Not with two frame buffers that take turns:** it goes by what was rendered last, and each of them has only every other
  picture.
- **With [`render2d`](../render2d) over it** ask both: a strip has to be made when either has changed.

## On two cores

`render()` changes nothing of the renderer, but for which strip was made. So two tasks, one on each core, can take one
strip after another until there are none left, each with buffers of its own. The
[example](./example) shows how. `begin()` and `draw()` do change the renderer, so both tasks
have to be done with one picture before the next begins.

## What it costs

**Time** for a picture of 320 x 240 on an ESP32-S3-BOX at 240 MHz, with the meshes in
external memory, until its last strip is made:

| What there is to see | triangles | on one core | on two | on two, lit |
|---|---|---|---|---|
| a room and a crate, textures all over the picture | 36 | 15 ms | 9 ms | 12 ms |
| a room full of furniture | 972 | 21 ms | 14 ms | 16 ms |
| a thing near by | 108 | 12 ms | 7 ms | 9 ms |
| a figure | 352 | 9 ms | 6 ms | 7 ms |
| a more detailed one | 628 | 11 ms | 7 ms | 8 ms |

**With a palette,** on one core, for a wall with a texture all over the picture, in external memory:

| texture | RGB565 | 8 bits | 4 bits |
|---|---|---|---|
| 64 x 64 | 8.4 ms | 9.1 ms | 10.7 ms |
| the same, lit | 12.4 ms | 13.7 ms | 15.3 ms |
| 256 x 256, which repeats and recedes, lit | 19.5 ms | 18.1 ms | 19.5 ms |

A large one can be faster with it, as more of it is in the cache. If some colors are left out that takes 3 to 7 ms
more, with a palette or without.

**Light** is worked out for each vertex: a lamp takes 0.3 ms for 1000 of those that it reaches. Without a texture its
color costs nothing more. On a texture the three colors have to be made darker one by one, on those triangles on which
the light is not white or gray. An ESP32-S3 does that to eight pixels at a time, so there it hardly takes longer. For a
wall with a texture of 64 x 64 all over the picture, on one core:

| light | RGB565 | 8 bits | 4 bits |
|---|---|---|---|
| none that counts (`lit = false`) | 8.4 ms | 9.1 ms | 10.7 ms |
| white | 12.4 ms | 13.7 ms | 15.3 ms |
| with a color | 13.6 ms | 14.3 ms | 15.9 ms |

**What can be seen through** is first drawn aside, and then put over what is there. For something in front of a wall and
all over the picture, on one core:

| | no texture | with one of 64 x 64 |
|---|---|---|
| it hides the wall | 6 ms | 12 ms |
| `Blend::Mix` | 11 ms | 18 ms |
| `Blend::Add` | 11 ms | 14 ms (not `lit`) |
| `Blend::Mix`, and each of 256 colors with its own opacity | | 33 ms |
| and each of 16, with the same light on all of it | | 21 ms |

Most such things are small: one that takes a twentieth of the picture takes a twentieth of that. With `Blend::Mix` the
triangles of a thing are also put in order in `draw()`: 0.03 ms for 20 of them, 0.5 ms for 220 and 2.6 ms for 960.

**Sprites, shadows and fog,** on one core:

| | |
|---|---|
| a puff of smoke of 70 x 70 pixels, with 16 colors that are more or less opaque | 1.5 ms |
| a glow as large, added | 1.1 ms |
| a spark of 2 x 9 pixels, along its way | 0.03 ms |
| the shadow of a box, a fifth of the picture | 3 ms |
| fog, wherever it begins | 2.9 ms |

An ESP32-S2 and a C3 do not calculate with floats themselves, so there it takes long to find out where things are: a spark
takes about 0.5 ms.

Giving the pixels to the display the other way round (`Config::swap_bytes`) takes 0.1 ms with
the vector instructions of an ESP32-S3, and 2 ms on one core without them.

**The display** may take longer than all of that. One on SPI at 40 MHz takes 31 ms for as many
pixels, so there are about 30 pictures a second at the most however fast they are made. Where only a
part of the picture changes it helps a lot to send [no more than that](#on-a-display), and to make no more: in the
[crates example](./crates_example) there are 75 to 100 pictures a second with that while a few things roll, where it would be 55, and about 240
once all lies still.

**Memory:** two buffers of a strip for each core that makes some, 25.6 KB each with 40
lines, one more to have one on its way to the display, and 24 bytes for each vertex, 8
for each triangle, 38 for each thing in view and 24 for each strip. The `Renderer` itself has 0.7 KB. `render()` takes up to 1.3 KB of stack on an
ESP32-S3, and 2.2 KB where there is something that can be seen through.
**Flash:** 42 KB on an ESP32, 45 KB on an ESP32-S3, and 55 to 66 KB on an ESP32-S2, C3 and P4. That is with sprites, 3 to
5 KB of it, and shadows, 1 to 2 KB, which are left out of a program that does not draw any.
`CONFIG_RENDER3D_GRAY_LIGHT_ON_TEXTURES` saves 7 to 10 KB: light has no color on textures then, but still on
everything else.

What makes a difference:

- **How much of the picture is covered**, and how often.
- **How long the lines are.** Of a wall of small triangles, on which a line of the picture has only ten pixels in each,
  most of the time is where these begin: that takes as long as six to ten pixels more. So make them no smaller than the light
  needs.
- **Internal memory** for the buffers of a strip, always. For the renderer itself it is worth
  1 to 3 ms with 1800 vertices, by how fast the external memory is: give it some from `heap_caps_malloc(..., MALLOC_CAP_INTERNAL)`
  where the allocator would take external memory for as much.
- **The larger caches** of an ESP32-S3 (`CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB`,
  `CONFIG_ESP32S3_DATA_CACHE_64KB`). The component itself is always optimized for speed.
- **Where textures are** makes none, up to 128 x 128 pixels: flash is as good as memory.

## On a computer

It is the same code in the `espp` library for C++ and Python, but there can be more in a picture:

| | on a microcontroller | on a computer |
|---|---|---|
| vertices in a mesh | 65,536 | 16,777,216 |
| vertices in view | 65,536 | 16,777,216 |
| meshes in view | 65,536 | 16,777,216 |
| the vertices of a triangle in a `Mesh` | `uint16_t` | `uint16_t` or `uint32_t` |

The `Config` has room for 2048 vertices unless it says so, there too. A picture has up to 2048 x 2048
pixels, and a texture 256 x 256, on both.

As many threads as you like can each make strips of a picture, just as the two cores do. On a laptop
(Apple M1 Pro) 2,700 boxes with textures on 1920 x 1080 pixels take about 10 ms with one thread and
3 ms with eight.

What is to be drawn on a microcontroller as well has to do without that. To see with C++ what it
would do, define `ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER` for all that is compiled. (With the
`espp` library, which is compiled without it, it does not link.)

## What it does not do

- **No shadows on what is not flat,** and none of lamps. No mirrors.
- **Light and the colors of vertices** go evenly over the picture from corner to corner, and not
  over the surface as a texture does. On a large triangle that reaches far ahead they are in the
  wrong place: make it of smaller ones.
- **Pixels of a texture stay pixels** from near by, and from far away it may flicker.
- **It loads no files.** Meshes and textures are arrays. The [`gltf`](../gltf) component makes them
  from .glb and .gltf files.
- The depth is known to 1/4096 of itself, so what is nearer together than that may show
  through. (On a picture much wider than 320 it is less exact at the far end of a triangle that
  reaches from right before the camera to far away.)

## Scene Lab

`web/scene_lab.html` shows a model from a .glb or .gltf file as a small display does, pixel by pixel:
turn it, pick the size of the display and of the textures, and read how much memory it takes, also
while the file is read, and the C++ that draws the same picture.

Its second tab is the room of the [crates example](./crates_example), with the same
simulation: put boxes, balls, capsules and the model in, tilt the room and throw balls, or stop the
time, move things about and see how far they are apart and where they touch. Switch the shadows, the dust and
the fog on and off, turn the light off so that the balls are lamps, or make a thing of glass or of light. It shows
the C++ for all of that, and which parts of a picture have to be sent to a display.

The third one is for [render2d](../render2d#scene-lab).

It is published with the other [web apps](https://esp-cpp.github.io/espp/apps/scene_lab.html). The
loader, the renderers, the collisions and the simulation are the same C++ as on a microcontroller,
compiled to WebAssembly by `console/build_wasm.sh` (with Emscripten), so to open the page from a
checkout run that first.

## Python

The `espp` package has it in `espp.render3d`. It is the same code, so one can see what a display will
show before there is one. (Only a pixel here and there is another, as numbers are not rounded quite
the same everywhere.)

```python
from espp import collision, render3d

renderer = render3d.Renderer(320, 240)
renderer.begin(render3d.Camera((0, 2, 5), (0, 0, 0)))
crate = collision.Box3f((0.5, 0.5, 0.5), radius=0.05)
renderer.draw(render3d.make_shape(crate), collision.Frame3f((1, 0, 0)), color=render3d.rgb565(200, 140, 60))
with open("picture.ppm", "wb") as file:
    file.write(b"P6 320 240 255\n" + renderer.picture())
```

A `Texture` takes pixels of four bytes, as `png.decode()` gives them, or with `palette=` the numbers of its colors,
which have four bytes each (there can be fewer than its bits can say). `with_palette()` is the same texture in
other colors.

`draw()` takes `blend=render3d.Blend.Mix` and `opacity=0.35`. `begin()` takes `lamps=[render3d.Lamp((0, 1, 0), reach=3, color=render3d.rgb565(255, 60, 40))]`,
`light_color`, `ambient_color` and `fog=render3d.Fog(4, 26)`. `draw_sprites([render3d.Sprite((0, 1, 0), width=0.5)], texture=puff)` and
`draw_shadow(mesh, frame)` are as in C++. [`render3d_camp.py`](../../python/render3d_camp.py) shows all of it.

`picture()` makes use of several threads by itself, and other threads of Python go on meanwhile. For a
large scene give the renderer room: `render3d.Renderer(1920, 1080, max_vertices=2_000_000,
max_triangles=1_000_000, max_meshes=50_000)`. `renderer.counts.left_out` is 0 if it was enough.

## Example

The [example](./example) draws the scene above, tells how long that takes on one core and on
two, and prints the picture as text, so that it runs on any board.

The [crates example](./crates_example) is a room full of crates and balls on an ESP32-S3-BOX-3:
tilt it, and they tumble to where down is now, and touch it to throw a ball in. They throw shadows, and what hits something
hard makes dust. Switch the light off, and the balls glow, and there are sparks.
