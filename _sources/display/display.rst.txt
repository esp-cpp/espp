Display
*******

The `display` component is responsible for managing the memory associated the
display buffer / video RAM (vram). It ensures that the LVGL subsystem is
configured appropriately.

It also provides ``espp::LcdTransferGate`` (``lcd_transfer_gate.hpp``), which
serializes the draws to a panel whose transfers complete asynchronously through
a single "transfer done" callback (e.g. the ESP32-P4 MIPI-DSI DPI panel with
DMA2D, or an i80 panel IO). It keeps one transfer in flight, releases LVGL's
flush only when that flush's own transfer completed, and lets direct
(application) draws block until the panel finished reading their data.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/display.inc
.. include-build-file:: inc/lcd_transfer_gate.inc
