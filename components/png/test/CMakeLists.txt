# Host tests of png (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(png_host_test DOCTEST SOURCES png_host_test.cpp ../src/png.cpp)
