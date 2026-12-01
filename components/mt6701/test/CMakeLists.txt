# Host tests of the Mt6701 driver (I2C against a fake I2C bus, and SSI) (see test/EsppTest.cmake).
# timer.cpp: on a host the encoder's update loop runs on espp::Timer.
espp_add_component_test(mt6701_host_test DOCTEST
  SOURCES mt6701_host_test.cpp ${ESPP_ROOT}/components/timer/src/timer.cpp
  LABELS driver)
