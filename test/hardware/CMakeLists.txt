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

# The tested components, plus the components their tests use that they do not
# depend on themselves (components/<name>/hardware_test/requires.txt: one
# component name per line, # for comments). Only the tests of the components in
# ESPP_HARDWARE_TESTS run. They all go into COMPONENTS, which limits the build
# to them (and their dependencies): main has no REQUIRES (see
# main/CMakeLists.txt), so it can use every one of them.
set(_required ${ESPP_HARDWARE_TESTS})
foreach(_component ${ESPP_HARDWARE_TESTS})
  set(_requires_file "${CMAKE_CURRENT_LIST_DIR}/../../components/${_component}/hardware_test/requires.txt")
  if(EXISTS "${_requires_file}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_requires_file}")
    file(STRINGS "${_requires_file}" _lines)
    foreach(_line ${_lines})
      string(REGEX REPLACE "#.*" "" _line "${_line}") # comments, also after a name
      string(STRIP "${_line}" _line)
      if(_line) # blank or comment-only lines
        list(APPEND _required ${_line})
      endif()
    endforeach()
  endif()
endforeach()
list(REMOVE_DUPLICATES _required)
string(REPLACE ";" " " _required "${_required}")
set(COMPONENTS "main esptool_py format ${_required}" CACHE STRING "Components to build" FORCE)

project(espp_hardware_tests)

set(CMAKE_CXX_STANDARD 23)
