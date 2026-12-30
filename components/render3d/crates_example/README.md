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
[Crates/I][3.125]: 42.8 pictures a second, 23.4 ms each: place 3.8, simulate 5.0, wait 1.9; make 10.6 + 15.8, compare 0.4 + 0.6, send 1.6 + 1.7; 21 % sent, 539 triangles, 4 awake, 5 contacts
[Crates/I][4.841]: 58.5 pictures a second, 17.1 ms each: place 3.5, simulate 2.5, wait 1.9; make 8.4 + 12.9, compare 0.4 + 0.5, send 0.5 + 0.2; 8 % sent, 505 triangles, 4 awake, 10 contacts
[Crates/I][6.548]: 58.8 pictures a second, 17.0 ms each: place 3.5, simulate 2.8, wait 1.7; make 8.2 + 12.9, compare 0.3 + 0.4, send 0.5 + 0.2; 5 % sent, 482 triangles, 4 awake, 11 contacts
[Crates/I][8.164]: 62.2 pictures a second, 16.1 ms each: place 3.4, simulate 1.6, wait 0.5; make 10.1 + 10.6, compare 0.3 + 0.4, send 0.1 + 0.1; 1 % sent, 480 triangles, 0 awake, 0 contacts
```

## Where the time goes

The display is on SPI at 40 MHz, so a whole picture of 320 x 240 takes 33 ms to send, and
there would be no more than 30 a second. From one picture to the next only a part of it
changes though: 20 % while everything tumbles, and nothing once it lies still. So
[dirty_regions](../../dirty_regions/README.md) compares each strip with checksums of what was
there before, and only the parts that changed are sent. Then it is 43 to 63 pictures a second.

In the dark it is 27 to 33 while a ball rolls, or 26 when one after another hits something: its light goes over most of the room, so most of the picture has to be
sent, and the walls are of more triangles, on which the light has a color. Once everything lies still it is 39.

While one picture is made the simulation already works on the next one. It takes about 5 ms
when nothing lies still, with 14 things and 70 contacts. To find out what a finger points at takes
about 1 ms, once for each touch.
