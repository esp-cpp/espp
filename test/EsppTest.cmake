# Helpers for espp's host tests: one executable per test, registered with
# ctest. Included by test/CMakeLists.txt, which defines the targets used here:
#
#   espp_host_test_includes  every component's include/ (+ the vendored
#                            headers the components use)
#   espp_host_test_support   the few component sources tests link (logger,
#                            task), as a static library
#   espp_doctest             doctest's header
#   espp_doctest_main        doctest's main(), for tests written with doctest
#
# espp_add_component_test(<name>
#     SOURCES <file>...         test sources (relative to the calling dir)
#     [DOCTEST]                 the test uses doctest: link its main()
#     [DOCTEST_CUSTOM_MAIN]     the test uses doctest with its own main()
#                               (DOCTEST_CONFIG_IMPLEMENT + doctest::Context)
#     [INCLUDES <dir>...]       extra include directories
#     [LIBS <target>...]        extra libraries
#     [LABELS <label>...]       extra ctest labels (the component's name is
#                               always one, plus "doctest" or "legacy")
#     [ARGS <arg>...]           arguments the test runs with
#     [TIMEOUT <seconds>]       ctest timeout (default 120)
#     [DIRECTORY <dir>])        the test's directory (default: the calling one)
#
# The test runs from its directory, so it can read fixtures (e.g. golden
# vectors) by relative path, and is labelled with its component's name.
include_guard(GLOBAL)

# The component a test belongs to: the path segment after components/.
function(_espp_test_component out_var dir)
  file(RELATIVE_PATH rel "${ESPP_ROOT}/components" "${dir}")
  string(REGEX MATCH "^[^/]+" component "${rel}")
  set(${out_var} "${component}" PARENT_SCOPE)
endfunction()

function(espp_add_component_test name)
  cmake_parse_arguments(T "DOCTEST;DOCTEST_CUSTOM_MAIN" "TIMEOUT;DIRECTORY" "SOURCES;INCLUDES;LIBS;LABELS;ARGS" ${ARGN})
  if(NOT T_SOURCES)
    message(FATAL_ERROR "espp_add_component_test(${name}): SOURCES is required")
  endif()
  if(NOT T_TIMEOUT)
    set(T_TIMEOUT 120)
  endif()
  if(NOT T_DIRECTORY)
    set(T_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
  endif()
  _espp_test_component(component "${T_DIRECTORY}")

  add_executable(${name} ${T_SOURCES})
  target_include_directories(${name} PRIVATE ${T_INCLUDES})
  target_link_libraries(${name} PRIVATE espp_host_test_includes espp_host_test_support ${T_LIBS})
  if(T_DOCTEST)
    target_link_libraries(${name} PRIVATE espp_doctest_main)
    set(kind doctest)
  elseif(T_DOCTEST_CUSTOM_MAIN)
    target_link_libraries(${name} PRIVATE espp_doctest)
    set(kind doctest)
  else()
    set(kind legacy)
  endif()

  add_test(NAME ${name} COMMAND ${name} ${T_ARGS} WORKING_DIRECTORY "${T_DIRECTORY}")
  set_tests_properties(${name} PROPERTIES
    LABELS "${component};${kind};${T_LABELS}"
    TIMEOUT ${T_TIMEOUT})
endfunction()

# espp_add_driver_test(<name> SOURCES <file>... [...])
#
# A doctest test for the driver of a chip, usually against the fake bus in
# test/include/fake_i2c_bus.hpp. It takes what espp_add_component_test() takes.
# Only the test itself is held to the warnings of the tests. The components'
# headers count as system headers here, and their sources (../src/...) are
# compiled without any: many drivers were written for the chips' compiler only.
# They also use arrays of variable length, which MSVC does not have.
function(espp_add_driver_test name)
  if(MSVC)
    message(STATUS "${name}: not built with MSVC, the drivers use arrays of variable length")
    return()
  endif()
  espp_add_component_test(${name} DOCTEST LABELS driver ${ARGN})
  get_target_property(directories espp_host_test_includes INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(${name} SYSTEM PRIVATE ${directories})
  foreach(argument IN LISTS ARGN)
    if(argument MATCHES "^\\.\\./.*\\.cpp$")
      set_source_files_properties("${argument}" PROPERTIES COMPILE_OPTIONS "-w")
    endif()
  endforeach()
endfunction()
