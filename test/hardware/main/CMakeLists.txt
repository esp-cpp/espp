# The runner plus every hardware test of the components in ESPP_HARDWARE_TESTS.
# CONFIGURE_DEPENDS: a test file added later is picked up by the next build.
set(test_sources "")
foreach(component ${ESPP_HARDWARE_TESTS})
  file(GLOB sources CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_LIST_DIR}/../../../components/${component}/hardware_test/*.cpp")
  if(NOT sources)
    message(FATAL_ERROR "components/${component}/hardware_test/ has no tests")
  endif()
  list(APPEND test_sources ${sources})
endforeach()

# No REQUIRES here, on purpose: ESP-IDF reads each component's requirements in
# an early `cmake -P` pass that does not see this project's cache or variables
# (ESPP_HARDWARE_TESTS is empty there), so a REQUIRES built from them would be
# empty. A main component without requirements requires every component in the
# build instead, and the project's COMPONENTS list (../CMakeLists.txt, from
# ESPP_HARDWARE_TESTS and each hardware_test/requires.txt) limits the build to
# the tested components and what they use. Adding a fixed REQUIRES would stop
# main from seeing the tested components.
#
# WHOLE_ARCHIVE: nothing references a test file's objects (doctest registers
# its test cases from static initializers), so without it the linker would drop
# them from the component archive and the app would run zero tests.
idf_component_register(
  SRCS "main.cpp" ${test_sources}
  INCLUDE_DIRS "../../../external/doctest"
  WHOLE_ARCHIVE)

# doctest on newlib: no POSIX signal handlers to install
target_compile_definitions(${COMPONENT_LIB} PRIVATE DOCTEST_CONFIG_NO_POSIX_SIGNALS)
