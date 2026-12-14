# The runner plus every hardware test of the components in ESPP_HARDWARE_TESTS.
set(test_sources "")
foreach(component ${ESPP_HARDWARE_TESTS})
  file(GLOB sources "${CMAKE_CURRENT_LIST_DIR}/../../../components/${component}/hardware_test/*.cpp")
  if(NOT sources)
    message(FATAL_ERROR "components/${component}/hardware_test/ has no tests")
  endif()
  list(APPEND test_sources ${sources})
endforeach()

# WHOLE_ARCHIVE: nothing references a test file's objects (doctest registers
# its test cases from static initializers), so without it the linker would drop
# them from the component archive and the app would run zero tests.
idf_component_register(
  SRCS "main.cpp" ${test_sources}
  INCLUDE_DIRS "../../../external/doctest"
  REQUIRES ${ESPP_HARDWARE_TEST_REQUIRES}
  WHOLE_ARCHIVE)

# doctest on newlib: no POSIX signal handlers to install
target_compile_definitions(${COMPONENT_LIB} PRIVATE DOCTEST_CONFIG_NO_POSIX_SIGNALS)
