# Camera

[![Badge](https://components.espressif.com/components/espp/camera/badge.svg)](https://components.espressif.com/components/espp/camera)

`espp::Camera` brings up a camera sensor and its capture pipeline and streams
every captured frame to a callback. It owns the whole lifecycle so that a board
support package only has to describe how its camera is wired:

- sensor bring-up: the SCCB (I2C) bus it shares with the board's other devices,
  its reset / power-down lines (GPIOs, or a callback for a reset on an IO
  expander), the MIPI D-PHY power;
- the capture format: RGB565 (little or big endian), RGB888, YUV422 (UYVY or
  YUYV), YUV420, greyscale, or RAW8 / RAW10 / RAW12 Bayer straight from the
  sensor - whatever the pipeline offers, with the frame size chosen from the
  sizes the sensor supports;
- a capture task that hands each frame (data, size, width, height, stride,
  format, exact fourcc, sequence, timestamp) to `Config::on_frame`;
- image controls (brightness, contrast, saturation, hue, mirror / flip,
  exposure, gain) routed to the ISP or the sensor, whichever implements them;
- stopping from any task, including from the frame callback itself, restarting
  with a new configuration, and recovering after a capture error.

It is built on Espressif's [esp_video](https://components.espressif.com/components/espressif/esp_video)
(V4L2) framework and the [esp_cam_sensor](https://components.espressif.com/components/espressif/esp_cam_sensor)
drivers. This version supports **MIPI-CSI** sensors on the **ESP32-P4**.

## Example

The [example](./example) streams from the ESP32-P4 Function EV Board's SC2336
camera module: it reports the frame rate and size, lists the image controls the
pipeline implements, mirrors the image, and restarts the camera in each pixel
format the pipeline offers.

## Usage

```cpp
espp::I2c i2c({.port = I2C_NUM_0, .sda_io_num = GPIO_NUM_7, .scl_io_num = GPIO_NUM_8,
               .sda_pullup_en = GPIO_PULLUP_ENABLE, .scl_pullup_en = GPIO_PULLUP_ENABLE});
espp::Camera camera({
    .sccb = {.bus = i2c.native_bus_handle()},
    .interface = espp::Camera::CsiConfig{},
    .format = espp::Camera::PixelFormat::YUV422_UYVY,
    .on_frame = [](const espp::Camera::Frame &frame) {
      // frame.data is valid only during this call
    },
});
camera.start();
```

Enable the capture device and the sensors that may be fitted in menuconfig:

```
CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE=y
CONFIG_CAMERA_SC2336=y
CONFIG_CAMERA_SC2336_AUTO_DETECT_MIPI_INTERFACE_SENSOR=y
# auto exposure / white balance for the ISP's processed formats
CONFIG_ESP_VIDEO_ENABLE_ISP_PIPELINE_CONTROLLER=y
```

`esp_video` probes every enabled sensor and uses the first that answers (the
others log probe errors), so enable only the sensors that may be connected.

## Notes

- **One camera at a time.** `esp_video` keeps one global pipeline, so `start()`
  on a second `Camera` fails while another is running.
- **The frame is borrowed.** `Frame::data` points into a capture buffer that is
  handed back to the pipeline when the callback returns: copy what must outlive
  the call, and keep the callback short (it runs on the camera task).
- **Stopping from the callback** is allowed: the teardown happens right after
  the callback returns (the task cannot join itself), and the next `start()` or
  `stop()` from another task completes it. `start()` from the callback after a
  `stop()` fails.
- **Reading controls back.** The ISP's controls can be read with
  `get_control()`; many sensor drivers cannot read theirs back (flip, exposure,
  gain), and `get_control()` returns `std::nullopt` for those.
- **Frame timing.** `esp_video` reports neither a sequence number nor a capture
  time, so `Frame::sequence` counts the frames since `start()` and
  `Frame::timestamp_us` is when the frame was received.

## Board support packages

The ESP32-P4 BSPs with a camera (the Function EV Board, the Waveshare
ESP32-P4-NANO / -ETH / -Module-DEV-KIT / -WIFI6-DEV-KIT and the M5Stack Tab5)
describe their camera with a `Camera::Config` (`camera_config()`) and keep their
`initialize_camera()` / `stop_camera()` API on top of `espp::Camera`;
`initialize_camera(const espp::Camera::Config &)` takes a modified configuration
(another pixel format, frame size, ...) and `camera()` gives access to the
image controls.

## Other chips and interfaces

The interface is a `std::variant` (`Config::interface`) and the backend sits
behind the public API (no V4L2 types in the header), so other connections can be
added without changing how a camera is used:

- **DVP sensors on the ESP32-S3 and ESP32-P4** (OV2640, OV3660, GC0308, ... - the
  XIAO ESP32S3 Sense and ESP32 Timer Camera class of boards): `esp_video`
  supports the ESP32-S3 / -P4 DVP (LCD_CAM) interface with the same V4L2 API
  (`CONFIG_ESP_VIDEO_ENABLE_DVP_VIDEO_DEVICE`, device `/dev/video2`), so a
  `DvpConfig { data pins, vsync, href, pclk, xclk pin + frequency, reset, pwdn }`
  alternative maps onto `esp_video_init_dvp_config_t` and reuses everything
  else, including JPEG from sensors that encode it.
- **The ESP32** (no `esp_video` support): a second backend on
  [esp32-camera](https://components.espressif.com/components/espressif/esp32-camera)
  (`esp_camera_init()` / `esp_camera_fb_get()` / `esp_camera_fb_return()`),
  selected at build time for that target. It delivers the same `Frame` to the
  same callback; formats map onto its `pixformat_t` (RGB565, YUV422, GREY,
  JPEG, RGB888) and controls onto its `sensor_t` setters.
- **SPI cameras** on the ESP32-C3 / -C5 / -P4 (`esp_video`'s SPI video device),
  and **USB UVC cameras** on the ESP32-P4 / -S3, fit the same pattern.
