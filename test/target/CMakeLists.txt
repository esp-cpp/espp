# ESP-IDF app that runs component target tests (components/<name>/target_test/
# *.cpp, written with doctest) on an ESP32, in QEMU or on hardware. See
# README.md; run_in_qemu.sh builds and runs it.
#
#   idf.py -DESPP_TARGET_TESTS="nvs" build      # which components' tests
cmake_minimum_required(VERSION 3.20)

set(ENV{IDF_COMPONENT_MANAGER} "0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(ESPP_TARGET_TESTS "nvs" CACHE STRING "Components whose target_test/ to build and run")

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/")
string(REPLACE ";" " " _tested "${ESPP_TARGET_TESTS}")
set(COMPONENTS "main esptool_py format ${_tested}" CACHE STRING "Components to build" FORCE)

project(espp_target_tests)

set(CMAKE_CXX_STANDARD 23)
