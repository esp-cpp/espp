# Host tests of the i2c component's new-API (I2cMasterBus / I2cMasterDevice /
# I2c) bus and device lifetimes, against a fake ESP-IDF I2C master driver
# (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(i2c_host_test DOCTEST
  SOURCES i2c_host_test.cpp fake_i2c_master.cpp ../src/i2c_master.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/fake_idf)
target_compile_definitions(i2c_host_test PRIVATE CONFIG_ESPP_I2C_USE_NEW_API=1)
