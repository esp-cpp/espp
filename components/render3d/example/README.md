# Render3D Example

This example shows the `render3d` component: a crate, a ball and a bar on a tiled
floor, seen by a camera that goes round them.

It draws 50 pictures of 320 x 240, tells how long one takes with one task and with a
second one on the other core, and prints the last one as text, so it needs no display and
runs on any board. (On a board with a display send each strip to it where this example does
nothing with it. The component's [README](../README.md) shows how.)

![The scene](./picture.png)

## How to use example

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to build projects.

## Example Output

On an ESP32-S3-BOX-3 at 240 MHz:

```
I: 178 of 412 triangles are in view and face the camera
I: a picture of 320 x 240 takes 11.0 ms with one task and 6.6 ms with two, on 2 cores
I:
I:
I:
I:
I:
I:
I:
I:                %#*      **%**#%#%%#%++=
I:               %#******   ++=+++=======+:::+++:::+++:::
I: ::::++++:::++++==++********+=========:=++::::+++::::+:::+++
I: +++++::::++++::**--==++********======++++++::::+++++::::++++::::
I: ::++++:++++::*****+++=-==++********==+=++::::+++++::::::::::++++
I: ::++:::::++++***+++==--::*--==++*******:::++++++:::::+++::++++++
I: +::::::::::::++++===--::::*+++=-==++***=++++::::::++++++::::::++
I: ++++++::::::++-=----:::::+::::::+++--=-::::::+++++++:::::::+++++
I: ::::+++++++::::::::::++++:::::::++++++++:::::::+++++++::+++++:::
I: ::++++++++:::::::+++:::::++++++++::::::::+++++++::::::::++++++++
I: ::::::::+++++++++::::::::++++++++:::::::::++++++++::::::::++++++
I: :::::::+++++++++:::::::::+++++++++::+++++++:::::::::+++++++++:::
I: :::::::::::::::++++++++++:::::::::++++++++++:::::::::++++++++++:
I: ++++::::::::::+++++++++++::::::::::++++++++++::::::::::+++++++++
I: +++:::::::::::++++++++++:::::::::::+++++++++++:::::+++++::::::::
I: ++:::::::::::+++++++++++::+++++++++::::::::::::+++++++++++::::::
I: ::++++++++++::::::::::::++++++++++++::::::::::::++++++++++++::::
I: Render3D example complete!
```
