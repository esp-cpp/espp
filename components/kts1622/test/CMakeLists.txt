# Host tests of the kts1622 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(kts1622_host_test SOURCES kts1622_host_test.cpp)
