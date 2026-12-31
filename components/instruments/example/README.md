# Instruments Example

`main/instruments_example.cpp` draws a 320 × 176 picture in eight-row strips.
The radar, oscilloscope, spectrum and 8 × 8 map use synthetic inputs.
The renderer adds labels to each strip before handing it to the output callback.

![Radar, signal trace, spectrum and depth grid](./dashboard.gif)

## How to use example

### Build and Flash

From this directory in an ESP-IDF shell with the espp submodules initialized, run

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

Replace PORT with the serial port. The application logs a checksum of one frame.
To connect a display, replace the checksum callback with a synchronous write of
320 columns for rows y through y + 7. The next strip reuses the same storage.
Convert RGB565 to the panel's byte order only once.

### Host preview

From the espp root with the fmt submodule initialized, run in Bash

```sh
c++ -std=c++20 -O2 -Icomponents/{instruments,widgets,render2d,collision,math,format}/include \
    -Icomponents/format/detail/fmt/include components/instruments/example/main/instruments_example.cpp \
    components/render2d/src/render2d.cpp -o dashboard
./dashboard
ffplay -f rawvideo -pixel_format rgb565le -video_size 320x176 -framerate 16 dashboard.rgb565
```

The output contains 48 frames in host byte order. Use rgb565be for a big-endian host.
