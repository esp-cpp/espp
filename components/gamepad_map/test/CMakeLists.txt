# Host tests of gamepad_map (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(gamepad_map_host_test DOCTEST SOURCES gamepad_map_host_test.cpp)
espp_add_component_test(gamepad_map_protocol_host_test
  DOCTEST
  SOURCES gamepad_map_protocol_host_test.cpp)
# gamepad_map_service_host_test is still a standalone main() test, to convert next
espp_add_component_test(gamepad_map_service_host_test SOURCES gamepad_map_service_host_test.cpp)
