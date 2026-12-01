# Host tests of the As5600 driver against a fake I2C bus (see test/EsppTest.cmake).
# timer.cpp: on a host the encoder's update loop runs on espp::Timer.
espp_add_component_test(as5600_host_test DOCTEST
  SOURCES as5600_host_test.cpp ${ESPP_ROOT}/components/timer/src/timer.cpp
  LABELS driver)
