# Host tests of the ads1x15 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(ads1x15_host_test SOURCES ads1x15_host_test.cpp ../src/ads1x15.cpp)
