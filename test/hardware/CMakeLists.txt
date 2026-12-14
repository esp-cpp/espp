# ESP-IDF app that runs component hardware tests (components/<name>/hardware_test/
# *.cpp, written with doctest) on a real board, with the peripherals they drive
# attached. See README.md; run_on_hardware.sh builds, flashes and runs it.
#
#   idf.py -DESPP_HARDWARE_TESTS="neopixel;rmt" build    # which components' tests
cmake_minimum_required(VERSION 3.20)

set(ENV{IDF_COMPONENT_MANAGER} "0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(ESPP_HARDWARE_TESTS "neopixel" CACHE STRING "Components whose hardware_test/ to build and run")

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/")
string(REPLACE ";" " " _tested "${ESPP_HARDWARE_TESTS}")
set(COMPONENTS "main esptool_py format ${_tested}" CACHE STRING "Components to build" FORCE)

project(espp_hardware_tests)

set(CMAKE_CXX_STANDARD 23)
