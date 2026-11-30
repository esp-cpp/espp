# Host tests of odrive_native (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(odrive_native_host_test DOCTEST SOURCES odrive_native_host_test.cpp)
espp_add_component_test(odrive_native_stream_test DOCTEST SOURCES odrive_native_stream_test.cpp)
