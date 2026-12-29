# Render2D Example

This example shows the `render2d` component: a windmill that turns, a rocket that flies in circles and a ball
that bounces, on a meadow made of tiles.

It draws 100 pictures of 320 x 240, tells how long one takes when all of it is drawn and when only what has
changed is, and prints the last one as text, so it needs no display and runs on any board. (On a board with a
display send each strip to it where this example does nothing with it. The component's [README](../README.md)
shows how.)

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
[Render2D Example/I][0.740]: all of the picture: 4.4 ms for each of 100 pictures, with 10.0 of 10 strips
[Render2D Example/I][1.070]: only what changes : 3.3 ms for each of 100 pictures, with 6.9 of 10 strips
[Render2D Example/I][1.075]: ===========-==@============-===============-====+==+==+======+==
[Render2D Example/I][1.078]: ==========-===============================-==========+==+==+==+=
[Render2D Example/I][1.087]: ==-====--=@@@=====-====--=========-====--=-=======-+==+======+==
[Render2D Example/I][1.096]: ====@-=====-@@@====@@@=====-==-=========@==-==-=========+==+==+=
[Render2D Example/I][1.105]: ===========-==%@=@@#=======-===@@==========-=================+==
[Render2D Example/I][1.114]: ==========-=@@@=@@========-====+@=========-===============-=====
[Render2D Example/I][1.123]: ==-====--=@@@====@@@===--=-====@@======--=-==-====-====--=-=====
[Render2D Example/I][1.132]: ===========-=======*@*=====-==-##@-========-==-============-==-=
[Render2D Example/I][1.141]: *************======*******=-===============-========@======-====
[Render2D Example/I][1.150]: ==========-===========*******=============-===============-=====
[Render2D Example/I][1.159]: ==-====--=-==-====-===*******=====-====--=-=======-====--=-=====
[Render2D Example/I][1.168]: ====@-=====-==-===========******===========-==-=========@==-==-=
[Render2D Example/I][1.177]: ===========-========@======-=******========-===============-====
[Render2D Example/I][1.186]: ==========-===============-=====********************************
[Render2D Example/I][1.195]: ==-====--=-=======-====--=-=====*************+===***************
[Render2D Example/I][1.204]: ========@==-==-============-==-============-=====@-========-==-=
[Render2D Example/I][1.213]: ===========-==========--@==-========@======-===============-====
[Render2D Example/I][1.222]: ==========-===============-===============-==::::===============
[Render2D Example/I][1.231]: ==-=@==-@@@==-==@=-====--=-=======-====--=-==-====-====--=======
[Render2D Example/I][1.240]: ===========-==-============-==-============-==-============-==-=
[Render2D Example/I][1.249]: Render2D example complete!
```
