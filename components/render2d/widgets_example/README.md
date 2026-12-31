# Widgets Example

`main/widgets_example.cpp` draws a 320 × 176 picture in eight-row strips.
The ring, sparkline and segmented meter show a simulated battery and signal.
It draws the same widgets twice. With a Raster, text and shapes draw directly into
each strip in call order.

![Charge meter, signal trace and segmented level indicator](./picture.png)

With a RendererCanvas they get smooth edges, and only strips that have changed are rendered. Here
the text is written with `kFont16` and `kFont24`, which have smooth edges as well, and above with the small font.

![The same with smooth edges](./smooth.png)

## How to use example

### Build and Flash

From this directory in an ESP-IDF shell with the espp submodules initialized, run

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

Replace PORT with the serial port. The application logs a checksum of one frame, and
how many strips have changed when the charge goes from 75 to 76 percent.
To connect a display, replace the checksum callback with a synchronous write of
320 columns for rows y through y + 7. The next strip reuses the same storage.
Convert RGB565 to the panel's byte order only once.

### Host preview

From the espp root with the fmt submodule initialized, run in Bash

```sh
c++ -std=c++20 -O2 -Icomponents/{render2d,dirty_regions,collision,math,format}/include \
    -Icomponents/format/detail/fmt/include components/render2d/widgets_example/main/widgets_example.cpp \
    components/render2d/src/render2d.cpp -o widgets
./widgets
ffplay -f rawvideo -pixel_format rgb565le -video_size 320x176 -autoexit -framerate 1 widgets.rgb565
```

The output contains two frames in host byte order, the second one with smooth edges. Use rgb565be for a big-endian host.
