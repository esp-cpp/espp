# Host tests of mcp266 (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(mcp266_driver_host_test DOCTEST SOURCES mcp266_driver_host_test.cpp)
espp_add_component_test(mcp266_host_test DOCTEST SOURCES mcp266_host_test.cpp)
# mcp266_protocol_host_test is still a standalone main() test, to convert next
espp_add_component_test(mcp266_protocol_host_test SOURCES mcp266_protocol_host_test.cpp)
