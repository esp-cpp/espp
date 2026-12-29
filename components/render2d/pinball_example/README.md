# Pinball Example

A small pinball table on an ESP32-S3-BOX or an ESP32-S3-BOX-3.

![A game of pinball](./pinball.webp)

- **Touch the left or the right half** of the display for that flipper, and with two fingers for both.
  Hold it, and the flipper stays up.
- **Tilt the box** to nudge the ball: to the left or the right, or steeper to make it fall faster and flatter to
  hold it back. What counts is how it is held a little differently from before, so hold it as you like.
- **Touch anywhere, or press the button** below the display or the boot button, to shoot the ball in, and for a
  new game when all three are lost.
- **Bumpers** are 100 points and throw the ball back. **All three lanes** at the top are 500, and **all
  three targets** on the left are 1000.

What makes it:

- [render2d](../README.md) draws the table, in strips on both cores. Only strips in which something moves are
  drawn again, about 3 of 10.
- [collision](../../collision/README.md) tells for all that the ball can hit how deep it is in it and
  which way is out. The flippers and the green bar are shapes that turn, so what they do to the ball is only how
  fast they are where they touch it.
- [dirty_regions](../../dirty_regions/README.md) finds the parts of a strip that have changed, and only those are
  sent: 2 to 3 % of the picture.
- `table.hpp` is the game: what is on the table, how the ball moves and what it looks like. It has nothing
  to do with the board, so it runs on a computer as well, where the host tests play it.
- `pinball_example.cpp` is the board: the display, both cores, the touchscreen, the buttons and the
  [ESP-BOX](../../esp-box/README.md)'s motion sensor.

## How to use example

### Hardware Required

An ESP32-S3-BOX, or an ESP32-S3-BOX-3. (It is the same program for both. It was tried on an ESP32-S3-BOX.)

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to build projects.

## Example Output

On an ESP32-S3-BOX, while the ball is on the table:

```
[Pinball/I][4.514]: 278 pictures a second, 3.60 ms each: place 0.40, play 1.23, wait 0.29; make 1.33 + 2.17, send 0.35 + 0.53; 2.9 of 10 strips, 2.1 % sent, 82 times asked for a distance, 10 points
[Pinball/I][6.513]: 251 pictures a second, 3.98 ms each: place 0.40, play 1.24, wait 0.36; make 1.59 + 2.67, send 0.38 + 0.58; 3.3 of 10 strips, 2.3 % sent, 91 times asked for a distance, 90 points
[Pinball/I][8.621]: 238 pictures a second, 4.20 ms each: place 0.40, play 1.27, wait 0.19; make 1.88 + 2.65, send 0.45 + 0.51; 3.5 of 10 strips, 2.5 % sent, 96 times asked for a distance, 300 points
[Pinball/I][10.592]: 255 pictures a second, 3.93 ms each: place 0.40, play 1.25, wait 0.24; make 1.60 + 2.34, send 0.42 + 0.54; 3.1 of 10 strips, 2.8 % sent, 89 times asked for a distance, 320 points
```

The times are for one picture: to put all things into it (`place`), to read the motion sensor and move the ball
(`play`), and to wait for the other core. `make` and `send` are what each of the two cores does with the strips.

## Where the time goes

A picture takes about 4 ms, so there are about 250 a second. The display shows no more than 60 or so of
them, but what is touched counts for the next picture. If all of the picture was sent each time it would be 30 a
second, as that alone takes 31 ms.

The ball moves in 600 steps a second, no more than 1.5 pixels each, so that it can not get through
anything. In each step it is compared with everything on the table: 38 shapes, in about 0.4 ms.
