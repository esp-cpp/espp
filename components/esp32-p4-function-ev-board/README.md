# ESP32-P4 Function EV Board

[![Badge](https://components.espressif.com/components/espp/esp32-p4-function-ev-board/badge.svg)](https://components.espressif.com/components/espp/esp32-p4-function-ev-board)

Board Support Package (BSP) for the Espressif **ESP32-P4 Function EV Board** used
together with the **ESP32-P4-HMI-Subboard**.

> [!IMPORTANT]
> **Display jumpers.** On the LCD adapter board, the `RST_LCD` and `PWM` signals
> are broken out on a header and must be wired to the ESP32-P4 main board for the
> display to work: connect **`RST_LCD` → J1 GPIO27** and **`PWM` → J1 GPIO26**
> (these are the LCD reset and backlight-PWM pins this BSP drives). Without these
> jumpers the panel never gets reset and the backlight PWM is unconnected, so the
> screen stays black even though everything initializes. See the
> [user guide](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32p4/esp32-p4-function-ev-board/user_guide.html)
> for the header pinout.

## Official board documentation

- [ESP32-P4-Function-EV-Board User Guide](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32p4/esp32-p4-function-ev-board/user_guide.html)
  (includes the ESP32-P4-HMI-Subboard)
- [ESP32-P4-Function-EV-Board overview page](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32p4/esp32-p4-function-ev-board/index.html)
- [Board schematic (PDF)](https://dl.espressif.com/dl/schematics/esp32-p4-function-ev-board-schematics_v1.52.pdf)
- [Espressif reference BSP (`esp-bsp`)](https://github.com/espressif/esp-bsp/tree/master/bsp/esp32_p4_function_ev_board)
- [ESP32-P4 Get Started (ESP-IDF)](https://docs.espressif.com/projects/esp-idf/en/stable/esp32p4/get-started/index.html)

### Display panels (HMI subboard)

Both panels plug into the shared LCD adapter board via its FPC connector:

- [LCD Adapter Board Schematic (PDF)](https://dl.espressif.com/dl/schematics/esp32-p4-function-ev-board-lcd-subboard-schematics.pdf)
- [LCD Adapter Board PCB Layout (PDF)](https://dl.espressif.com/dl/schematics/esp32-p4-function-ev-board-lcd-subboard-pcb-layout.pdf)

**EK79007 — 7", 1024x600** (the panel Espressif ships/documents for this board):

- [Display Datasheet (PDF)](https://dl.espressif.com/dl/schematics/display_datasheet.pdf)
- [EK79007AD display driver chip datasheet (PDF)](https://dl.espressif.com/dl/schematics/display_driver_chip_EK79007AD_datasheet.pdf)
- [EK73217BCGA display driver chip datasheet (PDF)](https://dl.espressif.com/dl/schematics/display_driver_chip_EK73217BCGA_datasheet.pdf)

**ILI9881C — 10.1", 800x1280**: a panel option supported by the BSP. Espressif
does not publish a dedicated LCD-subboard schematic/datasheet for this panel on
this board; refer to the
[esp-bsp `esp_lcd_ili9881c` driver](https://github.com/espressif/esp-bsp/tree/master/components/lcd/esp_lcd_ili9881c)
for the panel/timing details.

The `espp::Esp32P4FunctionEvBoard` class is a singleton hardware abstraction that
initializes and exposes the board's peripherals:

- **MIPI-DSI display** — Kconfig-selectable **EK79007 (7", 1024x600)** or
  **ILI9881C (10.1", 800x1280)** — with LVGL integration and PWM backlight.
- **GT911 capacitive multi-touch** — polled by default (the touch INT pin is not
  routed to the ESP32-P4 on this board), or **interrupt-driven** if you wire the
  INT pin from the LCD expansion header to a GPIO (see [Touch mode](#touch-mode-polling-vs-interrupt)).
- **ES8311 audio codec** (+ NS4150B speaker amplifier) over I2S, full duplex,
  through the `audio` component: 16-bit mono playback via `play_audio()` and
  recording from the onboard analog microphone via `start_audio_recording()`
  (16-bit mono at the speaker's sample rate, with adjustable analog gain via
  `microphone_volume()`).
- **10/100 Ethernet** (EMAC + IP101 RMII PHY) with DHCP.
- **microSD card** (4-bit SDMMC, powered via the on-chip LDO).
- **MIPI-CSI camera** — `espp::Camera` (esp_video / V4L2) delivering RGB565
  (or YUV / RAW, via `camera_config()`) frames to a callback via
  `initialize_camera()`; the SC2336 module sold with
  the board by default (see Camera below).
- **BOOT button**.

All on-board control lines are direct ESP32-P4 GPIOs (this board has no I/O
expander). The display touch, audio codec, and camera SCCB share a single I2C
bus (`SDA=GPIO7`, `SCL=GPIO8`).

## Display panel selection

The active panel is selected at **compile time via Kconfig**
(*ESP32-P4 Function EV Board Configuration* → display panel: EK79007 1024x600 by
default, or ILI9881C 800x1280). `initialize_lcd()` applies that panel's
resolution, DPI timing, backlight GPIO (26 for EK79007, 23 for ILI9881C), and
reset GPIO, and `get_display_controller()` / `display_width()` /
`display_height()` reflect the configured panel.

> [!NOTE]
> The BSP does **not** auto-detect the attached panel. Runtime probing (reading
> the panel ID over DSI) was tried but removed: the EK79007 does not answer DSI
> reads and the read poll has no timeout, which hung the boot watchdog. This
> matches Espressif's esp-bsp, which also selects the panel via Kconfig. Set the
> Kconfig choice to the panel you have.

## Touch mode (polling vs interrupt)

By default the GT911 is **polled** in a task, because the ESP32-P4-HMI-Subboard
does not route the touch INT pin to the ESP32-P4. The LCD expansion header *does*
expose the INT pin, so you can wire it to a free GPIO and switch to
**interrupt-driven** touch (lower CPU usage and latency):

- **Kconfig** (*ESP32-P4 Function EV Board Configuration*):
  - `ESP_P4_EV_BOARD_TOUCH_INTERRUPT` — use interrupt-driven touch instead of polling.
  - `ESP_P4_EV_BOARD_TOUCH_INTERRUPT_GPIO` — the GPIO the INT pin is wired to.
- **API**: `initialize_touch(callback, interrupt_pin)`. Pass `GPIO_NUM_NC` to
  poll, or a valid GPIO to read the GT911 from an interrupt on that pin. The
  default `interrupt_pin` (`touch_interrupt_default`) follows the Kconfig setting,
  so an unchanged `initialize_touch(cb)` call uses whichever mode you selected in
  Kconfig; pass an explicit GPIO to override at runtime.

## Example

See the [example](./example). It initializes the display + touch, shows a live
on-screen status read-out (panel, touch coordinates, SD, camera, Ethernet IP),
shows the live camera feed on its Camera tab, and brings up the SD card, audio,
Ethernet, and BOOT button.

## Peripheral status / notes

- **Ethernet**: uses the ESP-IDF internal EMAC with the **generic 802.3 PHY
  driver** (`esp_eth_phy_new_generic`) for the IP101. The dedicated
  `esp_eth_phy_ip101` driver is a separate registry component on ESP-IDF v6+, and
  this BSP does not pull it in, so the generic 802.3 driver is used instead — it
  drives the IP101 on this board. The RMII pinout is the
  ESP-IDF ESP32-P4 default (MDC=31, MDIO=52, REF_CLK in=50, TX_EN=49, TXD0=34,
  TXD1=35, CRS_DV=28, RXD0=29, RXD1=30; PHY reset=51, addr=1).
- **BOOT button**: GPIO35 is shared with Ethernet **RMII TXD1**, so the button
  cannot be used as a runtime input while Ethernet is enabled — claiming the pin
  would take down Ethernet TX. `initialize_button()` refuses (returns `false`)
  while Ethernet is active.
- **Camera**: `initialize_camera(callback)` brings up the MIPI-CSI receiver, ISP
  and sensor with `espp::Camera` (esp_video) and streams RGB565 frames (the largest the
  sensor offers up to 1280 wide; 1280x720 at ~30 fps with the SC2336) to the
  callback on a camera task. The sensor SCCB shares the internal I2C bus (the
  BSP hands the camera its bus handle); reset/power-down are not connected.
  The sensor is chosen in the esp_cam_sensor Kconfig: the example enables the
  SC2336; enable a different one (e.g. `CONFIG_CAMERA_OV5647`) for another
  module. `stop_camera()` is safe to call from the frame callback (the stop is
  deferred until the callback returns). For other formats (YUV, RAW, ...) or
  sizes, change `camera_config(on_frame)` and pass it to
  `initialize_camera(config)`; `camera()` gives the image controls. The camera uses the `esp_video` and
  `esp_cam_sensor` registry components, so projects using this BSP need the
  component manager enabled.
- This BSP requires PSRAM for the MIPI-DSI frame buffers and the camera capture
  buffers (see the example's
  `sdkconfig.defaults`).
- The Ethernet RMII pinout comes from the ESP-IDF ESP32-P4 software defaults
  (corroborated by the board docs) rather than a parsed schematic — verify
  against your board revision if Ethernet does not link.
