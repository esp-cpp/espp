# Host tests of the filters component (see test/EsppTest.cmake).
espp_add_component_test(lowpass_host_test DOCTEST SOURCES lowpass_host_test.cpp ../src/lowpass_filter.cpp)
