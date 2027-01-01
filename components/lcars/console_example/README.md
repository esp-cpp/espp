# Power console

The 320 × 176 console selects Power with a logical key, accepts a charge request and disables the button while charging. A RendererCanvas records the frame once. Keep the renderer between pictures to reuse its strip checksums.

![Power console](./picture.png)

## Build and run

From this directory in an ESP-IDF shell with the espp submodules initialized, run

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

Replace PORT with the serial port. The app logs a frame checksum. Replace the
checksum callback with a synchronous LCD write to drive a panel.

For a host program, link `main/console_example.cpp` with the installed
`espp::espp` CMake target. The executable writes `console.rgb565` in native byte order.
