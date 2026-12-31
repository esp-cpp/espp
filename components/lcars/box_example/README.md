# LCARS touchscreen on ESP32-S3-BOX and ESP32-S3-BOX-3

The same firmware drives the 320 × 240 LCD on both boards. At startup, `EspBox`
detects the TT21100 touch controller on the original ESP32-S3-BOX or the GT911
on the ESP32-S3-BOX-3 and selects the corresponding display and touch settings.

The four instrument pages use simulated readings. The Timing page shows measurements
from the device. At boot, let the benchmark finish and wait for **SIM** on Contacts.

![Contacts](./contacts.png)
![Range](./range.png)
![Signal](./signal.png)
![Power](./power.png)
![Timing](./timing.png)

These previews use the same panel renderer on a host with a recorded set of timings.

## Try the controls

Tap the arrows at the bottom left or swipe horizontally across the instrument.
Pages wrap, so a single left arrow from Contacts opens Timing. Tap and release
on the same key to activate it. Slide off the key before releasing to cancel.

| Page | Lower right key | What to check |
| --- | --- | --- |
| Contacts | HOLD | Freeze the sweep, then tap again to resume. |
| Range | UNIT | Toggle the nearest return between centimeters and inches. |
| Signal | GAIN | Double the waveform amplitude and return to normal. |
| Power | LOAD | Toggle the simulated current between 80 and 460 mA. |
| Timing | TEST | Rerun all four measurements and return to Timing. |

Touch events during the benchmark are discarded. The touch callback queues press
and release positions. The drawing task owns the panel and wakes for those events
even while the sweep is paused or the Timing page is stationary.

## Build and run

From this directory in an ESP-IDF shell with espp submodules initialized, replace
`PORT` with your board's USB Serial/JTAG port and run

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

## Read the benchmark

For each scene the example measures the first picture separately, then advances
48 times in 33 ms simulation steps. It yields one tick between samples. Interactive
animation targets 30 frames per second. The panel records commands once per frame,
renders changed 16-row strips, and passes changed regions to the LCD using two
alternating DMA buffers.

**WORK US** is the mean time in microseconds to prepare and submit each frame.
It includes time waiting on earlier SPI writes. The last DMA transfer may still
be in flight when the timer stops. **PIXELS** is the mean number of pixels sent
per frame, out of 76,800. USB logs separate drawing and submission, and report
the 95th percentile, maximum, frames over budget and omitted commands. Repeating
the last frame without advancing should produce `idle_pixels=0`.
