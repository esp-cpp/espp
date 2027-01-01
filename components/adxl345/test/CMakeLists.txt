# Host tests of the adxl345 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(adxl345_host_test SOURCES adxl345_host_test.cpp)
