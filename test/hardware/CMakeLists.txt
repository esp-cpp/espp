# ESP-IDF app that runs component hardware tests (components/<name>/hardware_test/
# *.cpp, written with doctest) on a real board, with the peripherals they drive
# attached. See README.md; run_on_hardware.sh builds, flashes and runs it.
#
#   idf.py -DESPP_HARDWARE_TESTS="neopixel;rmt" build    # which components' tests
cmake_minimum_required(VERSION 3.20)

set(ESPP_HARDWARE_TESTS "neopixel" CACHE STRING "Components whose hardware_test/ to build and run")
set(_components_dir "${CMAKE_CURRENT_LIST_DIR}/../../components")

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

# Most components only use ESP-IDF and other espp components: the app then
# builds with the component manager off and all of components/ available.
# Some also need packages from the ESP component registry (the camera's
# espressif/esp_video, ...), which only the component manager fetches. With it
# on, every component in the component directories has its manifest checked
# (and some exclude the chip under test), so the directories are limited to the
# espp components the tests need: the tested ones, their requires.txt, and
# everything those depend on (the espp/<name> entries of each idf_component.yml).
set(_closure "")
set(_queue ${_required} format)
set(_needs_component_manager OFF)
while(_queue)
  list(POP_FRONT _queue _name)
  if(_name IN_LIST _closure OR NOT EXISTS "${_components_dir}/${_name}/CMakeLists.txt")
    continue() # already seen, or an ESP-IDF component
  endif()
  list(APPEND _closure ${_name})
  set(_manifest "${_components_dir}/${_name}/idf_component.yml")
  if(EXISTS "${_manifest}")
    file(STRINGS "${_manifest}" _dependencies REGEX "^  [A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+:")
    foreach(_dependency ${_dependencies})
      string(REGEX REPLACE "^  ([^/]+)/([^:]+):.*" "\\1" _namespace "${_dependency}")
      string(REGEX REPLACE "^  ([^/]+)/([^:]+):.*" "\\2" _dependency_name "${_dependency}")
      if(_namespace STREQUAL "espp")
        list(APPEND _queue ${_dependency_name})
      else()
        set(_needs_component_manager ON)
      endif()
    endforeach()
  endif()
endwhile()

if(_needs_component_manager)
  set(ENV{IDF_COMPONENT_MANAGER} "1")
  set(EXTRA_COMPONENT_DIRS "")
  foreach(_name ${_closure})
    list(APPEND EXTRA_COMPONENT_DIRS "${_components_dir}/${_name}")
  endforeach()
else()
  set(ENV{IDF_COMPONENT_MANAGER} "0")
  set(EXTRA_COMPONENT_DIRS "${_components_dir}/")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

string(REPLACE ";" " " _required "${_required}")
set(COMPONENTS "main esptool_py format ${_required}" CACHE STRING "Components to build" FORCE)

project(espp_hardware_tests)

set(CMAKE_CXX_STANDARD 23)
