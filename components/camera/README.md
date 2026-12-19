# Camera

[![Badge](https://components.espressif.com/components/espp/camera/badge.svg)](https://components.espressif.com/components/espp/camera)

`espp::Camera` brings up a camera sensor and its capture pipeline and streams
every captured frame to a callback. It owns the whole lifecycle so that a board
support package only has to describe how its camera is wired:

- sensor bring-up: the SCCB (I2C) bus it shares with the board's other devices,
  its reset / power-down lines (GPIOs, or a callback for a reset on an IO
  expander), the MIPI D-PHY power;
- the capture format: RGB565 (little or big endian), RGB888, YUV422 (UYVY or
  YUYV), YUV420, greyscale, RAW8 / RAW10 / RAW12 Bayer straight from the
  sensor, or JPEG from sensors that encode it - whatever the pipeline offers,
  with the frame size chosen from the sizes the sensor supports;
- a capture task that hands each frame (data, size, width, height, stride,
  format, exact fourcc, sequence, timestamp) to `Config::on_frame`;
- image controls (brightness, contrast, saturation, hue, mirror / flip,
  exposure, gain) routed to the ISP or the sensor, whichever implements them;
- stopping from any task, including from the frame callback itself, restarting
  with a new configuration, and recovering after a capture error.

The backend depends on the chip, behind the same API:

| Chip | Interface | Backend | Formats |
|---|---|---|---|
| ESP32-P4 | MIPI-CSI (`CsiConfig`) | [esp_video](https://components.espressif.com/components/espressif/esp_video) (V4L2) + [esp_cam_sensor](https://components.espressif.com/components/espressif/esp_cam_sensor) | RGB565, RGB888, YUV422, YUV420, GREY (ISP), RAW8 / 10 / 12 |
| ESP32, ESP32-S3 | DVP (`DvpConfig`) | [esp32-camera](https://components.espressif.com/components/espressif/esp32-camera) | RGB565_BE, YUV422_YUYV, GREY, JPEG (if the sensor encodes it) |

## Example

The [example](./example) streams from the ESP32-P4 Function EV Board's SC2336
camera module: it reports the frame rate and size, lists the image controls the
pipeline implements, mirrors the image, and restarts the camera in each pixel
format the pipeline offers. The [ESP32 Timer Camera
example](../esp32-timer-cam/example) streams JPEG from its OV3660 over RTSP.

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

On the ESP32 / ESP32-S3 the sensor is on the parallel DVP interface, and
`esp32-camera` detects it (its supported sensors are enabled in its menuconfig,
all by default):

```cpp
espp::I2c sccb({.port = I2C_NUM_1, .sda_io_num = GPIO_NUM_25, .scl_io_num = GPIO_NUM_23,
                .sda_pullup_en = GPIO_PULLUP_ENABLE, .scl_pullup_en = GPIO_PULLUP_ENABLE});
espp::Camera camera({
    .sccb = {.bus = sccb.native_bus_handle()},
    .interface = espp::Camera::DvpConfig{
        .data_pins = {GPIO_NUM_32, GPIO_NUM_35, GPIO_NUM_34, GPIO_NUM_5,
                      GPIO_NUM_39, GPIO_NUM_18, GPIO_NUM_36, GPIO_NUM_19},
        .vsync_pin = GPIO_NUM_22, .href_pin = GPIO_NUM_26, .pclk_pin = GPIO_NUM_21,
        .xclk_pin = GPIO_NUM_27, .xclk_frequency_hz = 10'000'000,
        .reset_pin = GPIO_NUM_15,
    },
    .format = espp::Camera::PixelFormat::JPEG,
    .max_width = 640, // VGA
    .on_frame = [](const espp::Camera::Frame &frame) { /* ... */ },
});
camera.start();
```

## Notes

- **One camera at a time.** `esp_video` and `esp32-camera` each keep one global
  pipeline, so `start()` on a second `Camera` fails while another is running.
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
- **esp32-camera specifics (ESP32 / ESP32-S3).**
  - Its RGB565 is big-endian (`RGB565_BE`), and its YUV422 is `YUV422_YUYV`.
  - The frame sizes are its fixed list (QQVGA ... QSXGA): `width` / `height`
    must be one of them, or `max_width` (320 by default on these chips) picks
    the largest landscape one. The default format is `RGB565_BE`.
  - `DvpConfig::hmirror` / `vflip` set the sensor's mounting at every start,
    before the first frame.
  - The control ranges are each sensor driver's (e.g. contrast -2..2 on the
    OV2640, -3..3 on the OV3660 / OV5640); some drivers stub a control out,
    and `set_control()` then fails.
  - On the ESP32, keep the uncompressed formats at QVGA or below; JPEG is fine
    at any size the sensor offers.
  - On the ESP32-S3 the frames go into PSRAM by DMA (`esp32-camera`'s PSRAM
    DMA mode): copying uncompressed frames with the CPU cannot keep up there,
    and the driver would drop every one.
  - `supported_formats()` cannot enumerate: it reports the formats the driver
    can ask the detected sensor for.
  - The SCCB clock is `CONFIG_SCCB_CLK_FREQ` (not `SccbConfig::frequency_hz`).
  - The XCLK uses an LEDC timer and channel (`DvpConfig::xclk_ledc_*`, 0 / 0
    by default): keep them apart from other LEDC users.

## Board support packages

The BSPs with a camera (the ESP32-P4 Function EV Board, the Waveshare
ESP32-P4-NANO / -ETH / -Module-DEV-KIT / -WIFI6-DEV-KIT, the M5Stack Tab5 and
the ESP32 Timer Camera) describe their camera with a `Camera::Config`
(`camera_config()`) and keep their `initialize_camera()` / `stop_camera()` API
on top of `espp::Camera`;
`initialize_camera(const espp::Camera::Config &)` takes a modified configuration
(another pixel format, frame size, ...) and `camera()` gives access to the
image controls.

## Other chips and interfaces

The interface is a `std::variant` (`Config::interface`) and the backend sits
behind the public API (no V4L2 or esp32-camera types in the header), so other
connections can be added without changing how a camera is used:

- **DVP sensors on the ESP32-P4** (and on the ESP32-S3 through `esp_video`
  instead of `esp32-camera`): `esp_video` supports the LCD_CAM DVP interface
  with the same V4L2 API (`CONFIG_ESP_VIDEO_ENABLE_DVP_VIDEO_DEVICE`), so
  `DvpConfig` maps onto `esp_video_init_dvp_config_t` and reuses the V4L2
  backend.
- **SPI cameras** on the ESP32-C3 / -C5 / -P4 (`esp_video`'s SPI video device),
  and **USB UVC cameras** on the ESP32-P4 / -S3, fit the same pattern.
