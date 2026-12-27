# Host tests of linkage (see test/EsppTest.cmake and test/README.md).
# (the console's presets are checked against the golden geometries, so it sees ../console)
espp_add_component_test(linkage_host_test
  DOCTEST
  SOURCES linkage_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../console)
# The linkage console's C++ side (../console), which the web app runs in WebAssembly, with
# the functions the page calls.
espp_add_component_test(linkage_console_host_test
  DOCTEST
  SOURCES linkage_console_host_test.cpp ../console/linkage_console_wasm.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../console)
espp_add_component_test(four_bar_host_test
  DOCTEST
  SOURCES four_bar_host_test.cpp)
# (a few minutes under the sanitizers, without optimisation, on a slow machine)
espp_add_component_test(workspace_host_test
  DOCTEST
  TIMEOUT 600
  SOURCES workspace_host_test.cpp)
