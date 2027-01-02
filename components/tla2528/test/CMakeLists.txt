# Host tests of the tla2528 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(tla2528_host_test SOURCES tla2528_host_test.cpp)
