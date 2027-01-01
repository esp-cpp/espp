# Host tests of the mcp23x17 driver against a fake I2C bus (see test/EsppTest.cmake).
espp_add_driver_test(mcp23x17_host_test SOURCES mcp23x17_host_test.cpp)
