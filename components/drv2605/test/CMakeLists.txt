# Host tests of the Drv2605 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_component_test(drv2605_host_test DOCTEST SOURCES drv2605_host_test.cpp LABELS driver)
