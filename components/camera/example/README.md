# Camera Example

This example streams frames from a MIPI-CSI camera with `espp::Camera` and
reports what arrives:

- the capture device, frame size, pixel format and the sensor's native mode;
- the pixel formats the pipeline offers;
- the frame rate, the frame size in bytes and a rough brightness figure, every
  second;
- the image controls the pipeline implements and their ranges; it then mirrors
  the image for two seconds;
- with `CAMERA_EXAMPLE_TRY_ALL_FORMATS` (on by default), it stops and restarts
  the camera in every other pixel format the pipeline offers (RAW8, RGB888,
  YUV420, YUV422, ...) and reports the frames each one delivers.

## How to use example

### Hardware Required

An ESP32-P4 board with a MIPI-CSI camera. The defaults suit the
[ESP32-P4 Function EV Board](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32p4/esp32-p4-function-ev-board/)
with the SC2336 camera module sold with it (its SCCB on the board's I2C bus,
GPIO 7 / 8; no reset or power-down lines).

### Configure the project

```
idf.py menuconfig
```

Under `Camera Example Configuration`, set the SCCB pins and clock, the sensor's
reset / power-down GPIOs (if wired) and the widest frame size to use. Enable the
sensor that is fitted under `Component config -> Espressif Camera Sensors
Configurations` (and only that one: `esp_video` probes each enabled sensor, and
the others log probe errors).

### Build and Flash

Build the project and flash it to the board, then run monitor tool to view
serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to
build projects.

## Example Output

On the ESP32-P4 Function EV Board with its SC2336 module:

```
[Camera/I][1.716]: Camera streaming: MIPI-CSI 1280x720 RGB565 (2 buffers; sensor mode MIPI_2lane_24Minput_RAW8_1280x720_30fps)
[Camera Example/I][1.717]: MIPI-CSI camera: 1280x720 RGB565 (sensor mode MIPI_2lane_24Minput_RAW8_1280x720_30fps)
[Camera Example/I][1.719]: Pixel formats the pipeline offers: RAW8, RGB565, RGB888, YUV420, YUV422_UYVY
[Camera Example/I][2.731]: 1280x720 RGB565: 30.0 fps, 1843200 bytes per frame, mean sample 117
...
[Camera Example/I][6.744]: Control brightness: -128 - 127 (step 1, default 0)
[Camera Example/I][6.750]: Control contrast: 0 - 255 (step 1, default 128)
[Camera Example/I][6.759]: Control saturation: 0 - 255 (step 1, default 128)
[Camera Example/I][6.766]: Control hue: 0 - 359 (step 1, default 0)
[Camera Example/I][6.783]: Control hflip: 0 - 1 (step 1, default 0)
[Camera Example/I][6.800]: Control vflip: 0 - 1 (step 1, default 0)
[Camera Example/I][6.816]: Control exposure: 2 - 332 (step 1, default 238)
[Camera Example/I][6.826]: Control gain: 0 - 192 (step 1, default 0)
[Camera Example/I][6.833]: Mirrored the image
...
[Camera Example/I][10.052]: 1280x720 RAW8: 29.0 fps, 921600 bytes per frame, mean sample 23
[Camera Example/I][12.241]: 1280x720 RGB888: 29.0 fps, 2764800 bytes per frame, mean sample 65
[Camera Example/I][14.431]: 1280x720 YUV420: 29.0 fps, 1382400 bytes per frame, mean sample 113
[Camera Example/I][16.621]: 1280x720 YUV422_UYVY: 29.0 fps, 1843200 bytes per frame, mean sample 113
[Camera Example/I][17.622]: Camera example complete; streaming continues
```
