Camera
******

The ``espp::Camera`` component brings up a camera sensor and its capture
pipeline and streams every captured frame to a callback, in the pixel format the
application asks for: RGB565 / RGB888, YUV422 / YUV420, greyscale, or RAW Bayer
straight from the sensor. It owns the whole lifecycle - sensor reset, pipeline
start, capture buffers, stopping (also from within the frame callback),
restarting with a new configuration and recovering from capture errors - so the
board support packages with a camera only describe how it is wired.

The backend depends on the chip, behind the same API:

- **ESP32-P4**: MIPI-CSI sensors (``CsiConfig``) through Espressif's
  ``esp_video`` (V4L2) framework and the ``esp_cam_sensor`` drivers.
- **ESP32 and ESP32-S3**: parallel (DVP) sensors (``DvpConfig``: OV2640,
  OV3660, OV5640, GC0308, ...) through Espressif's ``esp32-camera`` driver, in
  RGB565 (big-endian), YUV422, greyscale or JPEG.

The connection is a ``std::variant`` (``Config::interface``), so other
interfaces can be added behind the same API (see the component README).

Configuration
-------------

- ``sccb``: the I2C master bus the sensor is on (usually a BSP's shared internal
  bus) and the SCCB clock.
- ``interface``: ``CsiConfig`` (ESP32-P4) with the sensor's reset / power-down
  GPIOs and whether the pipeline powers the MIPI D-PHY from the on-chip LDO, or
  ``DvpConfig`` (ESP32 / ESP32-S3) with the data, sync and clock pins, the XCLK
  frequency and LEDC timer / channel, the reset / power-down GPIOs, the JPEG
  quality and the sensor's mounting (mirror / flip, applied at every start).
- ``reset``: a callback that drives the sensor reset when it is not on a GPIO
  (e.g. on an IO expander).
- ``format``, ``width`` / ``height`` / ``max_width``: the pixel format and frame
  size; by default the largest size the sensor offers up to 1280 wide.
- ``buffer_count``, ``on_frame``, ``task_config``, ``log_level``.

Image controls (``set_control()``, ``get_control()``, ``control_range()``) are
routed to the ISP (brightness, contrast, saturation, hue) or the sensor (mirror,
flip, exposure, gain); with ``esp32-camera`` all of them but hue go to the
sensor.

.. ------------------------------- Example -------------------------------------

.. toctree::

   camera_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/camera.inc
