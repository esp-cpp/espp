# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.20)

# The component manager pulls the camera's managed dependencies
# (espressif/esp_video, esp_cam_sensor, esp_ipa), declared in
# components/camera/idf_component.yml.
set(ENV{IDF_COMPONENT_MANAGER} "1")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Only the espp components this example uses (not the whole components/ tree):
# with the component manager on, every discovered component's manifest is
# target-checked, and some espp components exclude the ESP32-P4.
set(EXTRA_COMPONENT_DIRS
  "../"
  "../../../components/base_component"
  "../../../components/cli"
  "../../../components/format"
  "../../../components/i2c"
  "../../../components/logger"
  "../../../components/task"
)

set(
  COMPONENTS
  "main esptool_py camera i2c logger"
  CACHE STRING
  "List of components to include"
  )

project(camera_example)

set(CMAKE_CXX_STANDARD 23)
