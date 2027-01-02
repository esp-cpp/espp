# Host tests of the pcf85063 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(pcf85063_host_test SOURCES pcf85063_host_test.cpp)
