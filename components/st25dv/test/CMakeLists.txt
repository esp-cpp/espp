# Host tests of the st25dv driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(st25dv_host_test SOURCES st25dv_host_test.cpp)
