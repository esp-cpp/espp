# Host tests of the qmi8658 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(qmi8658_host_test SOURCES qmi8658_host_test.cpp)
