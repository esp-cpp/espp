# Contact scanner

The 240 × 240 scanner draws three simulated returns on a radar sweep. It writes eight rows at a time with a Raster. Keep the readings and selected page fixed until the last strip has been sent.

![Contact scanner](./picture.png)

## Build and run

From this directory in an ESP-IDF shell with the espp submodules initialized, run

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

Replace PORT with the serial port. The app logs a frame checksum. Replace the
checksum callback with a synchronous LCD write to drive a panel.

For a host program, link `main/lcars_example.cpp` with the installed
`espp::espp` CMake target. The executable writes `lcars.rgb565` in native byte order.
