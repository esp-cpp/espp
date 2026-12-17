# M5Stack Tab5 Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/m5stack-tab5/badge.svg)](https://components.espressif.com/components/espp/m5stack-tab5)

The M5Stack Tab5 is a highly expandable, portable smart-IoT terminal development device featuring a dual-chip architecture with rich hardware resources. The main controller uses the **ESP32-P4** SoC based on the RISC-V architecture with 16 MB Flash and 32 MB PSRAM. The wireless module uses the ESP32-C6-MINI-1U, supporting Wi-Fi 6.

The `espp::M5StackTab5` component provides a singleton hardware abstraction for initializing and managing all the Tab5's subsystems including display, touch, audio, camera, IMU, power management, and expansion interfaces.

## Key Features

### Display & Touch
- 5″ 1280 × 720 IPS TFT screen via MIPI-DSI
- **Automatic display controller detection** (supports ILI9881, ST7123, or ST7121)
- Multi-touch (GT911 on ILI9881 units; integrated Sitronix TDDI touch on ST7123/ST7121 units)
- Adjustable backlight brightness control

### Audio System
- Dual audio codecs: ES8388 + ES7210 AEC front-end
- Dual-microphone array for voice recognition
- 1W speaker + 3.5mm headphone jack
- Hi-Fi recording and playback capabilities
- Built on the espp [`audio`](../audio) component: `initialize_audio()` /
  `deinitialize_audio()`, and `audio()` returns the `espp::Audio` instance

### Camera
- MIPI-CSI camera (SC202CS) brought up with espp's [`camera`](../camera)
  component (Espressif's `esp_video` / V4L2 pipeline: CSI receiver + ISP), with
  the ISP converting the sensor's RAW8 output to RGB565
- `initialize_camera(callback)` streams frames to the callback from a capture
  task, each one downscaled, rotated to the display and mirrored / flipped by
  the PPA (`set_camera_controls()`); the sensor's SCCB shares the internal I2C
  bus and its reset is on the IO expander
- For the sensor's own frames or other formats (YUV, RAW, ...), change
  `camera_config(on_frame)` and pass it to `initialize_camera(config)`;
  `camera()` returns the `espp::Camera`
- See the example's Camera tab for a live-feed display

### Sensors & IMU
- BMI270 6-axis sensor (accelerometer + gyroscope)
- Interrupt wake-up capability
- Real-time orientation and motion tracking

### Power Management
- Removable NP-F550 Li-ion battery
- MP4560 buck-boost converter
- IP2326 charge management (`set_charging_enabled()`, off by default; only
  enable it when `read_battery_status().is_present` is true, since the charger
  retrying to charge an empty battery bay pops the speaker periodically; the
  enabled charger also pops on every speaker transient, so the BSP pauses
  charging during playback and resumes it 3 s after the last sound, see
  `set_charging_pause_on_playback_enabled()`)
- INA226 real-time power monitoring
- Battery state of charge (`read_battery_status().charge_percent`) from
  `espp::BatteryLion` (the `battery` component): the pack's rest voltage with
  the charger off, plus the charge counted while it charges, since the voltage
  under charge reads high; 100 % when the IP2326 ends a charge (CHG_STAT).
  `initialize_battery_monitoring(BatteryConfig)`
  takes the pack's capacity and resistance (default: the 2000 mAh NP-F550).
- Multiple power modes for efficiency

### Communication & Expansion
- ESP32-C6 wireless module (Wi-Fi 6, Thread, ZigBee)
- USB-A Host + USB-C OTG ports
- RS-485 industrial interface with switchable 120Ω terminator
- Grove and M5-Bus expansion headers
- microSD card slot
- STAMP expansion pads for additional modules

### Real-Time Clock
- RX8130CE RTC with timed interrupt wake-up
- Battery-backed time keeping
- Programmable wake-up alarms

## Hardware Specifications

| Component | Specification |
|-----------|---------------|
| Main SoC | ESP32-P4NRW32 (RISC-V 32-bit dual-core 400 MHz + LP single-core 40 MHz) |
| Wireless SoC | ESP32-C6-MINI-1U (Wi-Fi 6 @ 2.4 GHz / Thread / ZigBee) |
| Flash | 16 MB |
| PSRAM | 32 MB |
| Display | 5-inch IPS TFT (1280 × 720) |
| Touch | GT911 (ILI9881 units) / integrated Sitronix TDDI (ST7123/ST7121 units) |
| Camera | SC2356 @ 2 MP (1600 × 1200) |
| Audio | ES8388 codec + ES7210 AEC |
| IMU | BMI270 6-axis (accelerometer + gyroscope) |
| Battery | NP-F550 2000mAh removable |
| Expansion | Grove, M5-Bus, STAMP pads, GPIO headers |

## Display Controller Auto-Detection

The M5Stack Tab5 hardware has shipped with three different MIPI-DSI display revisions:
- **ILI9881** panel + separate GT911 touch controller (original units)
- **ST7123** TDDI — integrated display + touch (units manufactured after Oct 2025)
- **ST7121** TDDI — integrated display + touch (newest units)

The BSP automatically detects which display controller is present during initialization:
1. It polls the Sitronix TDDI touch interface (I²C `0x55`) for its firmware
   version register: **1 → ST7121**, **3 → ST7123**. (The two ST parts need
   different init sequences and DSI lane rates and cannot be told apart by
   their DSI ID.)
2. If instead a GT911 touch controller ACKs (I²C `0x14`), the unit is the
   original **ILI9881** revision.
3. The detected controller type is logged for debugging.

This means your application code works seamlessly across all three hardware variants without any code changes. You can optionally query the detected controller type:

```cpp
auto& tab5 = espp::M5StackTab5::get();
tab5.initialize_lcd();

// Query the detected controller
auto controller_type = tab5.get_display_controller();
const char* controller_name = tab5.get_display_controller_name();
```

## Rendering into the panel's frame buffers

The DPI panel scans a frame buffer in PSRAM out to the display continuously. By
default the BSP creates one (`CONFIG_M5STACK_TAB5_DPI_NUM_FBS` = 1): LVGL
renders into separate draw buffers and every flush copies the area into that
frame buffer. With 2 (or 3) frame buffers an application can render straight
into them and show a finished frame by switching the panel to its buffer, with
no copy:

- `frame_buffers()` returns the panel's frame buffers (after
  `initialize_lcd()`), each `frame_buffer_size()` bytes, cache-line aligned.
  `esp_lcd_panel_draw_bitmap()` with a pointer inside one of them makes the
  panel switch to that buffer instead of copying it.
- `present_frame(frame_buffer)` switches the panel to a finished frame and
  waits until the panel scans it out (at most one refresh: about 17 ms, 21 ms
  on the ILI9881 panel), so the previous buffer is free to draw into:
  tear-free double buffering. The wait uses the DMA's frame-done event;
  `on_color_trans_done` cannot serve, because for a frame buffer the driver
  calls it before the switch. Tear-free therefore depends on that wait
  succeeding. On a timeout (default 100 ms) the switch stays queued and the
  call returns `false` rather than stalling: the caller carries on and the
  next frame may tear. After three consecutive timeouts (a frame-done event
  that never arrives, e.g. a panel / ESP-IDF combination whose callback does
  not fire) `present_frame()` disables its wait itself, with a warning, so
  the UI is not held at one frame per timeout for good; frames may then tear
  until `set_vsync_enabled(true)` re-arms it. `set_vsync_enabled(false)` skips
  the wait deliberately. The DIRECT-mode flush ignores the return value for
  the same reason: it never blocks LVGL on a missing event.
- `initialize_display({.render_to_frame_buffers_enabled = true})` sets LVGL up in DIRECT
  mode on two of them, with the BSP's flush calling `present_frame()` at the end
  of each frame. No draw buffers and no rotation scratch buffer are allocated.
  The display rotation must stay at 0 (LVGL cannot rotate in DIRECT mode).

```cpp
// menuconfig: M5Stack Tab5 Configuration -> Number of DPI frame buffers = 2
auto &tab5 = espp::M5StackTab5::get();
tab5.initialize_lcd();
tab5.initialize_display({.render_to_frame_buffers_enabled = true});
```

Measured on a Tab5 in an LVGL application (full-screen redraw, 720 x 1280
RGB565): 75.6 ms with full-frame double draw buffers copied into one frame buffer,
48.6 ms rendering into two frame buffers. Memory: two frame buffers take 3.7 MB of
PSRAM, against 5.5 MB for one frame buffer plus two full-frame draw buffers (and
the 1.8 MB rotation scratch buffer is not needed either). The frame buffers are
cache-line aligned, so they also satisfy a raised `LV_DRAW_BUF_ALIGN` (e.g. 128
for the PPA draw unit); so are the draw buffers `initialize_display()` allocates.

## LVGL's PPA draw unit

LVGL (9.6) can draw opaque fills and unscaled opaque images with the PPA
(`CONFIG_LV_USE_PPA`, `CONFIG_LV_USE_PPA_IMG`). It needs
`CONFIG_LV_DRAW_BUF_ALIGN` equal to the data cache line size (128), and short
PPA bursts like the BSP's own (`CONFIG_LV_PPA_BURST_LENGTH_64`: the DPI panel's
scan-out underruns under full-length ones). With it enabled, the flush waits
for its PPA rotation before returning instead of leaving it in flight while
LVGL draws the next area: with the two overlapping, the rotation's completion
never arrived and LVGL waited for the flush forever.

Measured on a Tab5 (a 1280 x 720 landscape launcher UI, rotated by the PPA in
partial draw buffers), it did not pay off: redraws averaged 88-91 ms with the
PPA draw unit, 85-88 ms with the rotation waited for but software drawing,
and 75 ms with software drawing and the rotation left in flight (the
default). Each PPA operation syncs the cache over the rows it touches, and
waiting for the rotation loses the overlap with drawing.

## Saving internal DMA-capable RAM

Applications that are short of internal DMA-capable RAM can skip the parts
they don't use. The SD card driver, for example, needs some of that RAM for
unaligned transfers.

- `initialize_audio(config)` with `config.playback_enabled` /
  `config.recording_enabled` (an `AudioConfig`, i.e. `espp::Audio::AppConfig`,
  started from `default_audio_config()`) sets up only the directions it is asked for. Each I2S channel has a DMA
  ring of about 11.5 KB and its own task, whose stack is in internal RAM.
  Without recording there is no ES7210 setup and `start_audio_recording()`
  fails. Without playback there is no ES8388 setup and `play_audio()` queues
  nothing.
- `initialize_lcd({.dma2d_enabled = false})` keeps CPU copies for
  `esp_lcd_panel_draw_bitmap()` instead of the DMA2D engine, which saves
  about 3 KB. Rotated LVGL flushes don't use `draw_bitmap()` (the PPA rotates
  them straight into the frame buffer), so an application that always
  rotates loses nothing.

```cpp
auto &tab5 = espp::M5StackTab5::get();
tab5.initialize_lcd({.dma2d_enabled = false});          // always rotated
auto audio_config = tab5.default_audio_config();
audio_config.recording_enabled = false;                 // playback only
tab5.initialize_audio(audio_config);
```

## Example

The [example](./example) shows how to use the `espp::M5StackTab5` hardware abstraction component to initialize and use various subsystems of the Tab5.

