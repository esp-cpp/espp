# Host tests of the Ina226 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_component_test(ina226_host_test DOCTEST SOURCES ina226_host_test.cpp LABELS driver)
