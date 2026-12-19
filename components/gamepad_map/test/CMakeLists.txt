# Host tests of gamepad_map (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(gamepad_map_host_test DOCTEST SOURCES gamepad_map_host_test.cpp)
espp_add_component_test(gamepad_map_protocol_host_test
  DOCTEST
  SOURCES gamepad_map_protocol_host_test.cpp)
espp_add_component_test(gamepad_map_service_host_test DOCTEST SOURCES gamepad_map_service_host_test.cpp)
# The virtual device (../virtual): the web app example's device side on one
# thread, as the console's "virtual device" runs it (in WebAssembly).
espp_add_component_test(virtual_gamepad_map_host_test
  DOCTEST
  SOURCES virtual_gamepad_map_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../virtual)
espp_add_component_test(gamepad_state_host_decoders_host_test
  DOCTEST
  SOURCES gamepad_state_host_decoders_host_test.cpp)
