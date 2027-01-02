# Host tests of the icm20948 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(icm20948_host_test SOURCES icm20948_host_test.cpp ../src/icm20948.cpp)
