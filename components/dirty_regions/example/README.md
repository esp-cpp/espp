# Dirty Regions Example

This example shows the `dirty_regions` component: a ball goes to and fro, a bar grows in a corner, and only
what has changed is sent.

It plays the display itself, so it runs on any board. In the end it looks whether that shows the last
picture, and prints which parts of it were sent. (For a board with a display, send each region to it instead:
the component's [README](../README.md) shows how.)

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

On an ESP32-S3-BOX at 240 MHz:

```
[Dirty Regions Example/I][0.419]: 201 pictures of 160 x 80: 6.6 % of the pixels were sent, in 1.0 regions each
[Dirty Regions Example/I][0.420]: to find them took 112 us for each picture
[Dirty Regions Example/I][0.426]: the display shows the last picture, for which this was sent:
[Dirty Regions Example/I][0.435]:   ....................................####
[Dirty Regions Example/I][0.442]:   ....................................####
[Dirty Regions Example/I][0.450]:   ........................................
[Dirty Regions Example/I][0.457]:   ........................................
[Dirty Regions Example/I][0.465]:   ........................................
[Dirty Regions Example/I][0.472]:   ........................................
[Dirty Regions Example/I][0.480]:   ........................................
[Dirty Regions Example/I][0.488]:   ....................############........
[Dirty Regions Example/I][0.495]:   ....................############........
[Dirty Regions Example/I][0.503]:   ....................############........
[Dirty Regions Example/I][0.510]: Dirty Regions example complete!
```
