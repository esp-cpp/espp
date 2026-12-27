# PNG Example

This example shows the `png` component: it decodes a small picture that is a part of
the program, tells how long that takes, and prints it as text. So it needs no display and
runs on any board.

![The picture](./main/island.png)

`make_island.py` makes the picture.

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
I: 780 bytes are 128 x 48 pixels, decoded in 2.5 ms
I: ................................................................
I: ..........:::::::::::...........................................
I: :::::::-----------------::::::::::::::::::::==:--:==::::::::::::
I: -----------+++++++++-----------------------=--------=-----------
I: ----+++++++++++++++++++++++-------------------::----------------
I: +++++*******%%@@@%%*******++++++++++++++++++++-+++++++++++++++++
I: ************%@@@@@%*********************=****--********=********
I: ************%@@@@@%**************%%*%%*%%%*%%%*%%*%%%*%%********
I: :.....::..:++%...*....:+::.:::.....:...:++:...:....:::.::+:.....
I: +::.:::.....*..*%%%:..::....:::.::+:.........:+:..:::....::..:++
I: .....::..:+%%...**...:+::.:::.....:...:++:...:....:::..:+:......
I: ::.:::....**..*%%%*.**:....:::.::+:.........:+:..:::....::..:++:
I: PNG example complete!
```
