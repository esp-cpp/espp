# Dirty Regions Example

This example shows the `dirty_regions` component: a ball goes to and fro, a bar grows in a corner, and only
what has changed is sent.

It plays the display itself, so it runs on any board. In the end it looks whether that shows the last
picture, and prints which parts of it were sent. (On a board with a display
it takes a second buffer to send each region to it: the component's [README](../README.md) shows how.)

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
[Dirty Regions Example/I][0.422]: 201 pictures of 160 x 80: 6.6 % of the pixels were sent, in 1.0 regions each
[Dirty Regions Example/I][0.422]: to find them took 126 us for each picture
[Dirty Regions Example/I][0.429]: the display shows the last picture, for which this was sent:
[Dirty Regions Example/I][0.438]:   ....................................####
[Dirty Regions Example/I][0.445]:   ....................................####
[Dirty Regions Example/I][0.453]:   ........................................
[Dirty Regions Example/I][0.460]:   ........................................
[Dirty Regions Example/I][0.468]:   ........................................
[Dirty Regions Example/I][0.475]:   ........................................
[Dirty Regions Example/I][0.483]:   ........................................
[Dirty Regions Example/I][0.490]:   ....................############........
[Dirty Regions Example/I][0.498]:   ....................############........
[Dirty Regions Example/I][0.505]:   ....................############........
[Dirty Regions Example/I][0.513]: Dirty Regions example complete!
```
