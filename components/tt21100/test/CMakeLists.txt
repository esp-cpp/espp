# Host tests of the tt21100 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(tt21100_host_test SOURCES tt21100_host_test.cpp)
