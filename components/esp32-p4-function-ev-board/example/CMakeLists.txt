# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.20)

# The component manager is needed to pull the managed camera components
# (espressif/esp_video + espressif/esp_cam_sensor). They are declared as
# dependencies of espp's camera component (its idf_component.yml), which the
# BSP depends on, and fetched transitively.
set(ENV{IDF_COMPONENT_MANAGER} "1")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Enumerate the specific espp component dirs (rather than globbing the whole
# components/ tree): with the component manager enabled, every discovered
# component's manifest is target-checked, and some espp components declare
# targets that exclude esp32p4. Listing only what this example needs avoids
# those false incompatibilities.
set(EXTRA_COMPONENT_DIRS
  "../"
  "../../../components/audio"
  "../../../components/base_component"
  "../../../components/base_peripheral"
  "../../../components/camera"
  "../../../components/cdr"
  "../../../components/cli"
  "../../../components/codec"
  "../../../components/display"
  "../../../components/display_drivers"
  "../../../components/ethernet"
  "../../../components/format"
  "../../../components/gt911"
  "../../../components/i2c"
  "../../../components/input_drivers"
  "../../../components/interrupt"
  "../../../components/led"
  "../../../components/logger"
  "../../../components/lvgl"
  "../../../components/ping"
  "../../../components/reflect_cpp"
  "../../../components/rtps"
  "../../../components/sdcard"
  "../../../components/socket"
  "../../../components/spi"
  "../../../components/task"
  "../../../components/thread_pool"
  "../../../components/timer"
  "../../../components/touch"
)

set(
  COMPONENTS
  "main esptool_py esp32-p4-function-ev-board display lvgl cdr rtps ping"
  CACHE STRING
  "List of components to include"
  )

project(esp32_p4_function_ev_board_example)

set(CMAKE_CXX_STANDARD 23)
