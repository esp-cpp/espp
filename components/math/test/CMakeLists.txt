# Host tests of math (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(math_3d_host_test DOCTEST SOURCES math_3d_host_test.cpp)
espp_add_component_test(math_2d_host_test DOCTEST SOURCES math_2d_host_test.cpp)
espp_add_component_test(units_host_test DOCTEST SOURCES units_host_test.cpp)
espp_add_component_test(range_mapper_host_test DOCTEST SOURCES range_mapper_host_test.cpp)
