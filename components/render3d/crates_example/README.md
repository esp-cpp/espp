# Crates Example

A room full of crates and balls on an ESP32-S3-BOX-3 or an ESP32-S3-BOX.

- **Tilt it**, and everything slides and tumbles to where down is now.
- **Drag a crate or a ball**, and it goes with your finger and pushes away what is in its way. Let
  go of it, and it falls, or flies on if you swing it. While you hold it, it is bright all over.
- **Touch beside them**, and a ball flies in.
- **The round button** below the display switches gravity off, and on again.
- **The boot button** switches the light off, and on again. In the dark the balls glow, each in its color, and
  shine on what they roll past.
- What hits something hard throws up dust, or sparks in the dark.
- One of the crates is of glass.
- In the corner is how many pictures there are in a second.

![The room, tilted to the right](./picture.png) ![In the dark, tilted to the left](./dark.png)

What makes it:

- [render3d](../README.md) draws the room, in strips on both cores.
- [collision](../../collision/README.md) finds where things touch: `contacts()` gives all
  the places, so that a crate lies on another one and a pile stands.
- `world.hpp` is a small simulation on top of that. It pushes things apart, lets them rub
  against each other, and leaves alone what lies still, until something touches it or it is
  tilted. It also finds what a finger points at, and pulls it along. It is a part of this example,
  and the [Scene Lab](https://esp-cpp.github.io/espp/apps/scene_lab.html) in the browser runs it
  as well.
- `effects.hpp` is what flies about for a moment, the glow round a lamp, and where in a room something has its
  shadow. The Scene Lab uses it too.
- `room.hpp` is what there is in the room, what it looks like, and what a finger does. What you hold
  stays as far away as it was, or comes nearer where it would be in the floor or in a wall.
- With the light on everything throws a shadow on the floor, on the wall behind and on the one at the left. That
  of a ball is made of a disc that faces the light, which has 14 triangles instead of about 200.
- In the dark each ball is a `render3d::Lamp`, with a `render3d::Sprite` round it whose texture is added to
  what is behind it. The walls are of 6 x 6 squares then, as light is worked out at the
  corners of triangles.
- The dust and the sparks are sprites as well. `World::hits()` tells what came together in a step, where and how fast.
- [render2d](../../render2d/README.md) writes the number of pictures over the room, into the same strips.
- [dirty_regions](../../dirty_regions/README.md) finds out which parts of a strip are not as they were, and
  only those are sent.
- The [ESP-BOX](../../esp-box/README.md)'s motion sensor says where down is.

## How to use example

### Hardware Required

An ESP32-S3-BOX-3, or an ESP32-S3-BOX.

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to build projects.

## Example Output

On an ESP32-S3-BOX that lies on a table, from when everything falls in until it lies still:

```
[Crates/I][2.833]: 48.9 pictures a second, 20.4 ms each: place 4.1, simulate 5.4, wait 2.4; make 7.0 + 13.6, compare 0.2 + 0.5, send 1.3 + 1.9; 4.6 of 10 strips, 22 % sent, 534 triangles, 5 awake, 13 contacts
[Crates/I][4.021]: 84.8 pictures a second, 11.8 ms each: place 3.7, simulate 2.7, wait 0.1; make 4.8 + 5.3, compare 0.1 + 0.2, send 0.3 + 0.4; 2.2 of 10 strips, 7 % sent, 552 triangles, 4 awake, 6 contacts
[Crates/I][7.734]: 78.8 pictures a second, 12.7 ms each: place 3.7, simulate 2.9, wait 0.8; make 4.9 + 8.0, compare 0.1 + 0.2, send 0.3 + 0.7; 3.0 of 10 strips, 4 % sent, 529 triangles, 4 awake, 10 contacts
[Crates/I][11.536]: 236.6 pictures a second, 4.2 ms each: place 3.4, simulate 0.8, wait 0.0; make 0.0 + 0.0, compare 0.0 + 0.0, send 0.0 + 0.0; 0.0 of 10 strips, 0 % sent, 539 triangles, 0 awake, 0 contacts
```

## Where the time goes

The display is on SPI at 40 MHz, so a whole picture of 320 x 240 takes 33 ms to send, and
there would be no more than 30 a second. From one picture to the next only a part of it
changes though: 20 % while everything tumbles, and nothing once it lies still. So a strip in which
nothing has changed is not even made, as `Renderer::has_changed()` tells. The others
[dirty_regions](../../dirty_regions/README.md) compares with checksums of what was
there before, and only the parts that changed are sent. Then it is about 50 pictures a second while all of it tumbles,
75 to 100 while a few things still roll, and about 240 once it lies still.

In the dark it is 28 to 37 while balls roll: the light of each goes over most of the room, so all strips have changed and most
of the picture has to be sent, and the walls are of more triangles, on which the light has a color. Once everything lies still
it is 218.

While one picture is made the simulation already works on the next one. It takes about 5 ms
when nothing lies still, with 14 things and 70 contacts. To find out what a finger points at takes
about 1 ms, once for each touch.
