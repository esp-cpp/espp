# Render2D Example

This example shows the `render2d` component: a windmill that turns, a rocket that flies in circles and a ball
that bounces, on a meadow made of tiles.

It draws 100 pictures of 320 x 240, tells how long one takes when all of it is drawn and when only what has
changed is, and prints the last one as text, so it needs no display and runs on any board. (On a board with a
display send each strip to it where this example does nothing with it, and take a second buffer. The component's
[README](../README.md) shows how.)

![The scene](./picture.png)

- `scene.hpp` has all that is in the picture.
- `art.hpp` has the tiles and the rocket, made when it is compiled.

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
[Render2D Example/I][0.756]: all of the picture: 4.5 ms for each of 100 pictures, with 10.0 of 10 strips
[Render2D Example/I][1.104]: only what changes : 3.5 ms for each of 100 pictures, with 6.9 of 10 strips
[Render2D Example/I][1.109]: ===========-==@============-===============-====+==+==+======+==
[Render2D Example/I][1.112]: ==========-===============================-==========+==+==+==+=
[Render2D Example/I][1.121]: ==-====--=@@@=====-====--=========-====--=-=======-+==+======+==
[Render2D Example/I][1.130]: ====@-=====-@@@====@@@=====-==-=========@==-==-=========+==+==+=
[Render2D Example/I][1.139]: ===========-==%@=@@#=======-===@@==========-=================+==
[Render2D Example/I][1.148]: ==========-=@@@=@@========-====+@=========-===============-=====
[Render2D Example/I][1.157]: ==-====--=@@@====@@@===--=-====@@======--=-==-====-====--=-=====
[Render2D Example/I][1.166]: ===========-=======*@*=====-==-##@-========-==-============-==-=
[Render2D Example/I][1.175]: *************======*******=-===============-========@======-====
[Render2D Example/I][1.184]: ==========-===========*******=============-===============-=====
[Render2D Example/I][1.193]: ==-====--=-==-====-===*******=====-====--=-=======-====--=-=====
[Render2D Example/I][1.202]: ====@-=====-==-===========******===========-==-=========@==-==-=
[Render2D Example/I][1.211]: ===========-========@======-=******========-===============-====
[Render2D Example/I][1.220]: ==========-===============-=====********************************
[Render2D Example/I][1.229]: ==-====--=-=======-====--=-=====*************+===***************
[Render2D Example/I][1.238]: ========@==-==-============-==-============-=====@-========-==-=
[Render2D Example/I][1.247]: ===========-==========--@==-========@======-===============-====
[Render2D Example/I][1.256]: ==========-===============-===============-==::::===============
[Render2D Example/I][1.265]: ==-=@==-@@@==-==@=-====--=-=======-====--=-==-====-====--=======
[Render2D Example/I][1.274]: ===========-==-============-==-============-==-============-==-=
[Render2D Example/I][1.284]: Render2D example complete!
```
