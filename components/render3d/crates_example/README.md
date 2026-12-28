# Crates Example

A room full of crates and balls on an ESP32-S3-BOX-3 or an ESP32-S3-BOX.

- **Tilt it**, and everything slides and tumbles to where down is now.
- **Drag a crate or a ball**, and it goes with your finger and pushes away what is in its way. Let
  go of it, and it falls, or flies on if you swing it. While you hold it, it is bright all over.
- **Touch beside them**, and a ball flies in.
- **The round button** below the display switches gravity off, and on again, and so does the boot
  button.

![The room, tilted to the right](./picture.png)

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
- `changes.hpp` finds out which part of a strip is not as it was, and only that is sent.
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

On an ESP32-S3-BOX-3 that lies on a table, from when everything falls in until it lies still:

```
[Crates/I][2.455]: 57.8 pictures a second, 17.3 ms each: place 2.1, simulate 4.6, wait 0.5; make 6.3 + 9.9, compare 1.6 + 2.5, send 2.2 + 2.4; 25 % sent, 485 triangles, 5 awake, 9 contacts
[Crates/I][3.827]: 73.2 pictures a second, 13.7 ms each: place 2.1, simulate 2.4, wait 0.7; make 6.9 + 9.0, compare 1.2 + 1.7, send 0.4 + 0.7; 9 % sent, 483 triangles, 5 awake, 13 contacts
[Crates/I][5.213]: 72.5 pictures a second, 13.8 ms each: place 2.1, simulate 3.0, wait 0.5; make 6.8 + 9.1, compare 1.0 + 1.7, send 0.3 + 0.5; 7 % sent, 484 triangles, 5 awake, 14 contacts
[Crates/I][12.688]: 84.6 pictures a second, 11.8 ms each: place 2.0, simulate 0.9, wait 0.0; make 7.9 + 7.8, compare 1.0 + 1.0, send 0.0 + 0.0; 0 % sent, 487 triangles, 0 awake, 0 contacts
```

## Where the time goes

The display is on SPI at 40 MHz, so a whole picture of 320 x 240 takes 33 ms to send, and
there would be no more than 30 a second. From one picture to the next only a part of it
changes though: 25 % while everything tumbles, and nothing once it lies still. So each
strip is compared with checksums of what was there before, and only the columns from the
first to the last that changed are sent. Then it is 58 to 85 pictures a second.

While one picture is made the simulation already works on the next one. It takes about 5 ms
when nothing lies still, with 14 things and 70 contacts. To find out what a finger points at takes
about 1 ms, once for each touch.
