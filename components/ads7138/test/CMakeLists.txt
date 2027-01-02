# Host tests of the ads7138 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(ads7138_host_test SOURCES ads7138_host_test.cpp)
