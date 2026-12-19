Camera
******

The ``espp::Camera`` component brings up a camera sensor and its capture
pipeline and streams every captured frame to a callback, in the pixel format the
application asks for: RGB565 / RGB888, YUV422 / YUV420, greyscale, or RAW Bayer
straight from the sensor. It owns the whole lifecycle - sensor reset, pipeline
start, capture buffers, stopping (also from within the frame callback),
restarting with a new configuration and recovering from capture errors - so the
board support packages with a camera only describe how it is wired.

It is built on Espressif's ``esp_video`` (V4L2) framework and the
``esp_cam_sensor`` drivers, and supports MIPI-CSI sensors on the ESP32-P4. The
connection is a ``std::variant`` (``Config::interface``) so that DVP sensors on
the ESP32-S3 / -P4, and an ``esp32-camera`` backend for the ESP32, can be added
behind the same API (see the component README).

Configuration
-------------

- ``sccb``: the I2C master bus the sensor is on (usually a BSP's shared internal
  bus) and the SCCB clock.
- ``interface``: ``CsiConfig`` with the sensor's reset / power-down GPIOs and
  whether the pipeline powers the MIPI D-PHY from the on-chip LDO.
- ``reset``: a callback that drives the sensor reset when it is not on a GPIO
  (e.g. on an IO expander).
- ``format``, ``width`` / ``height`` / ``max_width``: the pixel format and frame
  size; by default the largest size the sensor offers up to 1280 wide.
- ``buffer_count``, ``on_frame``, ``task_config``, ``log_level``.

Image controls (``set_control()``, ``get_control()``, ``control_range()``) are
routed to the ISP (brightness, contrast, saturation, hue) or the sensor (mirror,
flip, exposure, gain).

.. ------------------------------- Example -------------------------------------

.. toctree::

   camera_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/camera.inc
