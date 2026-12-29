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
[Render2D Example/I][0.782]: all of the picture: 4.8 ms for each of 100 pictures, with 10.0 of 10 strips
[Render2D Example/I][1.154]: only what changes : 3.7 ms for each of 100 pictures, with 6.9 of 10 strips
[Render2D Example/I][1.160]: ===========-==@============-===============-====+==+==+======+==
[Render2D Example/I][1.162]: ==========-===============================-==========+==+==+==+=
[Render2D Example/I][1.171]: ==-====--=@@@=====-====--=========-====--=-=======-+==+======+==
[Render2D Example/I][1.180]: ====@-=====-@@@====@@@=====-==-=========@==-==-=========+==+==+=
[Render2D Example/I][1.189]: ===========-==%@=@@#=======-===@@==========-=================+==
[Render2D Example/I][1.198]: ==========-=@@@=@@========-====+@=========-===============-=====
[Render2D Example/I][1.207]: ==-====--=@@@====@@@===--=-====@@======--=-==-====-====--=-=====
[Render2D Example/I][1.216]: ===========-=======*@*=====-==-##@-========-==-============-==-=
[Render2D Example/I][1.225]: *************======*******=-===============-========@======-====
[Render2D Example/I][1.234]: ==========-===========*******=============-===============-=====
[Render2D Example/I][1.243]: ==-====--=-==-====-===*******=====-====--=-=======-====--=-=====
[Render2D Example/I][1.252]: ====@-=====-==-===========******===========-==-=========@==-==-=
[Render2D Example/I][1.261]: ===========-========@======-=******========-===============-====
[Render2D Example/I][1.271]: ==========-===============-=====********************************
[Render2D Example/I][1.280]: ==-====--=-=======-====--=-=====*************+===***************
[Render2D Example/I][1.289]: ========@==-==-============-==-============-=====@-========-==-=
[Render2D Example/I][1.298]: ===========-==========--@==-========@======-===============-====
[Render2D Example/I][1.307]: ==========-===============-===============-==::::===============
[Render2D Example/I][1.316]: ==-=@==-@@@==-==@=-====--=-=======-====--=-==-====-====--=======
[Render2D Example/I][1.325]: ===========-==-============-==-============-==-============-==-=
[Render2D Example/I][1.334]: Render2D example complete!
```
