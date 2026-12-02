# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.20)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# espp's components, from this repository; the USB Host Library (`usb`) and
# the HID class driver espp::UsbHost uses come from the ESP Component Registry
set(EXTRA_COMPONENT_DIRS
  "../../../components/base_component"
  "../../../components/dispatcher"
  "../../../components/format"
  "../../../components/gamepad_map"
  "../../../components/hid-rp"
  "../../../components/logger"
  "../../../components/persistent_data"
  "../../../components/serialization"
  "../../../components/stream_frame"
  "../../../components/switch_pro"
  "../../../components/task"
  "../../../components/timer"
  "../../../components/usb_host"
)

set(
  COMPONENTS
  "main esptool_py switch_pro usb_host"
  CACHE STRING
  "List of components to include"
  )

project(switch_pro_host_example)

set(CMAKE_CXX_STANDARD 23)
