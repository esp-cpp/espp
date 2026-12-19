# ESP32-TIMER-CAM Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/esp32-timer-cam/badge.svg)](https://components.espressif.com/components/espp/esp32-timer-cam)

The ESP32 TimerCam is a little usb-c webcamera using the ESP32. It has a little
blue LED, a real-time clock (RTC), and supports battery operation with battery
voltage monitoring as well.

The `espp::EspTimerCam` component provides a singleton hardware abstraction for
initializing the I2C, LED, RTC, ADC and camera subsystems.

The camera (an OV3660 on the parallel DVP interface) runs on
[`espp::Camera`](../camera): `camera_config()` describes it (pins, its own SCCB
bus, JPEG up to VGA), `initialize_camera()` starts it with that configuration
or a modified one (another pixel format or frame size, JPEG quality, task), and
`camera()` gives access to its image controls. The sensor is mounted upside
down, so `camera_config()` flips it vertically (`DvpConfig::vflip`).

## Example

The [example](./example) shows how to use the `espp::EspTimerCam` hardware
abstraction component to initialize the RTC, the LED and the camera on the
ESP32-TimerCam, and streams the camera's JPEG frames over RTSP.
