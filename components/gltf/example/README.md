# glTF Example

This example shows the `gltf` component: it reads a small rocket that is a part of the
program, tells what is in it and how long that takes, and prints a picture of it as text.
So it needs no display and runs on any board. (The [`render3d`](../../render3d) component's
README shows how a picture goes to a display.)

![The rocket](./picture.png)

`make_rocket.py` makes the model, as a program for 3D models would write it: a body with a
texture, one fin that is there three times, a nozzle in one color, and a flame with a color
for each vertex.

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
I: read 11596 bytes in 10.3 ms: 333 vertices, 344 triangles and 1 texture, 21622 bytes
I:   body: 182 triangles, with a texture
I:   nozzle: 56 triangles, in one color
I:   flame: 70 triangles, with a color for each vertex
I:   fin 1: 12 triangles, in one color
I:   fin 2: 12 triangles, in one color
I:   fin 3: 12 triangles, in one color
I: drew it in 6.5 ms, with the text:
I:
I:
I:
I:
I:                                             -----
I:                                       %%%%*----:
I:                                   ##########*::
I:                                ############**=
I:                              ########****:+=+
I:                  :::::::::....###******:--:=
I:               ::::::::::*....******+++:-:-
I:                   :::::*******+..++++==-
I:                      +***+++....+====-
I:                      -++++++===----.
I:                    ----====-----.
I:                  #%@---::------
I:                 *##%%@:: -----
I:                +**      ----:
I:                        --:
I:                        :
I:
I:
I:
I:
I: glTF example complete!
```
