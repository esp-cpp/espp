# Host tests of dirty_regions (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(dirty_regions_host_test DOCTEST SOURCES dirty_regions_host_test.cpp ../src/dirty_regions.cpp)
