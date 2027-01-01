# espp host tests: every components/**/test/ directory, built for the host and
# run with ctest.
#
#   cmake -S test -B build/test
#   cmake --build build/test -j
#   ctest --test-dir build/test --output-on-failure        # everything
#   ctest --test-dir build/test -L stream_frame            # one component
#   ctest --test-dir build/test -L doctest                 # doctest-based only
#
# A test directory with a CMakeLists.txt declares its tests with
# espp_add_component_test() (see EsppTest.cmake). In one without, each *.cpp
# is registered as a standalone test with its own main() (exit 0 = pass): the
# form every test had before doctest, kept until each is converted.
cmake_minimum_required(VERSION 3.20)
project(espp_host_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug)
endif()

get_filename_component(ESPP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
include(${CMAKE_CURRENT_SOURCE_DIR}/EsppTest.cmake)

if(MSVC)
  # C4201: anonymous structs in unions (e.g. hid-rp's gamepad_imu.hpp), a
  # deliberate, universally supported extension
  add_compile_options(/W4 /WX /wd4201 /utf-8 /D_USE_MATH_DEFINES /D_CRT_SECURE_NO_WARNINGS)
else()
  add_compile_options(-Wall -Wextra -Werror -Wno-comment)
endif()
# Bounds-check the standard library's containers and spans in every test, with
# libstdc++ and with libc++: an out-of-range index aborts instead of reading
# past the end (each define is ignored by the other library).
add_compile_definitions(_GLIBCXX_ASSERTIONS
  _LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE)

find_package(Threads REQUIRED)

# Every component's include/, plus the vendored headers they use (as system
# headers: their warnings are not ours to fix).
add_library(espp_host_test_includes INTERFACE)
file(GLOB component_includes LIST_DIRECTORIES true "${ESPP_ROOT}/components/*/include")
target_include_directories(espp_host_test_includes INTERFACE ${component_includes}
  # test helpers, e.g. fake_i2c_bus.hpp
  "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(espp_host_test_includes SYSTEM INTERFACE
  "${ESPP_ROOT}/components/format/detail/fmt/include"
  "${ESPP_ROOT}/components/serialization/detail/alpaca/include"
  "${ESPP_ROOT}/components/hid-rp/detail/hid-rp/hid-rp"
  "${ESPP_ROOT}/components/state_machine/detail/magic_enum/include")
foreach(header
    "${ESPP_ROOT}/components/format/detail/fmt/include/fmt/format.h"
    "${ESPP_ROOT}/components/gltf/detail/cgltf/cgltf.h"
    "${ESPP_ROOT}/external/doctest/doctest/doctest.h")
  if(NOT EXISTS "${header}")
    message(FATAL_ERROR "${header} is missing: run git submodule update --init "
      "components/format/detail/fmt components/serialization/detail/alpaca "
      "components/hid-rp/detail/hid-rp components/state_machine/detail/magic_enum "
      "components/gltf/detail/cgltf external/doctest")
  endif()
endforeach()

# The component sources tests link against.
add_library(espp_host_test_support STATIC
  "${ESPP_ROOT}/components/logger/src/logger.cpp"
  "${ESPP_ROOT}/components/task/src/task.cpp")
target_link_libraries(espp_host_test_support PUBLIC espp_host_test_includes Threads::Threads)

add_library(espp_doctest INTERFACE)
target_include_directories(espp_doctest SYSTEM INTERFACE "${ESPP_ROOT}/external/doctest")
add_library(espp_doctest_main STATIC doctest_main.cpp)
target_link_libraries(espp_doctest_main PUBLIC espp_doctest)

enable_testing()

# Every test directory under components/ (at any depth, e.g. an example's
# test/), skipping vendored code: anything under detail/, and components that
# are git submodules themselves (esp-dsp, lvgl, littlefs, esp-nimble-cpp),
# whose own test/ trees use their own frameworks and appear after a
# `git submodule update --init --recursive`.
file(GLOB_RECURSE test_sources CONFIGURE_DEPENDS RELATIVE "${ESPP_ROOT}"
  "${ESPP_ROOT}/components/*.cpp")
set(test_dirs "")
foreach(src ${test_sources})
  # (managed_components has what the build of an example downloaded)
  if(src MATCHES "/(detail|managed_components)/" OR NOT src MATCHES "/test/[^/]+\\.cpp$")
    continue()
  endif()
  string(REGEX MATCH "^components/[^/]+" component "${src}")
  if(EXISTS "${ESPP_ROOT}/${component}/.git")
    continue()
  endif()
  get_filename_component(dir "${src}" DIRECTORY)
  list(APPEND test_dirs "${dir}")
endforeach()
list(REMOVE_DUPLICATES test_dirs)
list(SORT test_dirs)

foreach(dir ${test_dirs})
  string(REPLACE "/" "_" binary_dir "${dir}")
  if(EXISTS "${ESPP_ROOT}/${dir}/CMakeLists.txt")
    add_subdirectory("${ESPP_ROOT}/${dir}" "${binary_dir}")
  else()
    # A directory of standalone main() tests: register each file.
    file(GLOB legacy_tests "${ESPP_ROOT}/${dir}/*.cpp")
    foreach(test_file ${legacy_tests})
      get_filename_component(name "${test_file}" NAME_WE)
      espp_add_component_test(${name} SOURCES "${test_file}" DIRECTORY "${ESPP_ROOT}/${dir}")
    endforeach()
  endif()
endforeach()
