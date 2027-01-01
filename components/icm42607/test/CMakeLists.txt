# Host tests of the icm42607 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(icm42607_host_test SOURCES icm42607_host_test.cpp)
