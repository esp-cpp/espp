# Host tests of the Icm42607 driver against a fake I2C bus (see test/EsppTest.cmake).
# Not with MSVC: BasePeripheral::write_many_to_register() has an array of variable length.
if(NOT MSVC)
  espp_add_component_test(icm42607_host_test DOCTEST SOURCES icm42607_host_test.cpp LABELS driver)
  target_compile_options(icm42607_host_test PRIVATE -Wno-missing-braces -Wno-vla-cxx-extension)
endif()
espp_add_driver_test(icm42607_registers_host_test SOURCES icm42607_registers_host_test.cpp)
