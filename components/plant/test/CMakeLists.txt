# Host tests of plant (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(plant_host_test DOCTEST SOURCES plant_host_test.cpp ../src/plant.cpp)
