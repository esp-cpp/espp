# Crates Example

A room full of crates and balls on an ESP32-S3-BOX-3 or an ESP32-S3-BOX.

- **Tilt it**, and everything slides and tumbles to where down is now.
- **Drag a crate or a ball**, and it goes with your finger and pushes away what is in its way. Let
  go of it, and it falls, or flies on if you swing it. While you hold it, it is bright all over.
- **Touch beside them**, and a ball flies in.
- **The round button** below the display switches gravity off, and on again.
- **The boot button** switches the light off, and on again. In the dark the balls glow, each in its color, and
  shine on what they roll past.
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
- `room.hpp` is what there is in the room, what it looks like, and what a finger does. What you hold
  stays as far away as it was, or comes nearer where it would be in the floor or in a wall.
- In the dark each ball is a `render3d::Lamp`, with a square round it that faces the camera, whose texture is added to
  what is behind it. The walls are of 6 x 6 squares then, as light is worked out at the
  corners of triangles.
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
[Crates/I][2.454]: 59.6 pictures a second, 16.8 ms each: place 2.1, simulate 3.8, wait 0.5; make 7.7 + 10.2, compare 0.4 + 0.6, send 2.4 + 2.2; 20 % sent, 408 triangles, 6 awake, 15 contacts
[Crates/I][3.852]: 71.9 pictures a second, 13.9 ms each: place 2.1, simulate 2.6, wait 0.4; make 8.0 + 10.1, compare 0.3 + 0.5, send 0.5 + 0.3; 8 % sent, 426 triangles, 4 awake, 7 contacts
[Crates/I][6.697]: 70.9 pictures a second, 14.1 ms each: place 2.1, simulate 3.2, wait 0.1; make 7.6 + 10.5, compare 0.3 + 0.5, send 0.8 + 0.3; 2 % sent, 429 triangles, 5 awake, 14 contacts
[Crates/I][10.655]: 85.2 pictures a second, 11.7 ms each: place 2.0, simulate 0.8, wait 0.0; make 8.6 + 9.2, compare 0.3 + 0.3, send 0.0 + 0.0; 0 % sent, 435 triangles, 0 awake, 0 contacts
```

## Where the time goes

The display is on SPI at 40 MHz, so a whole picture of 320 x 240 takes 33 ms to send, and
there would be no more than 30 a second. From one picture to the next only a part of it
changes though: 20 % while everything tumbles, and nothing once it lies still. So
[dirty_regions](../../dirty_regions/README.md) compares each strip with checksums of what was
there before, and only the parts that changed are sent. Then it is 60 to 85 pictures a second.

In the dark it is 28 to 34 while a ball rolls: its light goes over most of the room, so most of the picture has to be
sent, and the walls are of more triangles, on which the light has a color. Once everything lies still it is 41.

While one picture is made the simulation already works on the next one. It takes about 5 ms
when nothing lies still, with 14 things and 70 contacts. To find out what a finger points at takes
about 1 ms, once for each touch.
