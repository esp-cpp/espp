# Display Component

[![Badge](https://components.espressif.com/components/espp/display/badge.svg)](https://components.espressif.com/components/espp/display)

The `display` component is responsible for managing the memory associated the
display buffer / video RAM (vram). It ensures that the LVGL subsystem is
configured appropriately.

`espp::LcdTransferGate` (`lcd_transfer_gate.hpp`) serializes the draws to a
panel whose transfers complete asynchronously through one "transfer done"
callback (e.g. the ESP32-P4 MIPI-DSI DPI panel with DMA2D, or an i80 panel IO),
so that LVGL's flush is released only by its own transfer's completion and
direct application draws (`write_lcd_lines()`) block until the panel finished
reading their data. The ESP32-P4 and SmartPanlee BSPs use it.

The display buffers it allocates (`DynamicMemoryConfig`) are aligned to
`LV_DRAW_BUF_ALIGN`, and their size is rounded up to a multiple of it. LVGL
refuses display buffers that are not aligned to it, so buffers you provide
yourself (`StaticMemoryConfig`) must be aligned too; the display logs an error
if they are not. A raised `LV_DRAW_BUF_ALIGN` is needed, for example, by LVGL's
PPA draw unit on the ESP32-P4 (`LV_USE_PPA`), which requires it to equal the
data cache line size (`CONFIG_CACHE_L2_CACHE_LINE_SIZE`, 128 by default).
