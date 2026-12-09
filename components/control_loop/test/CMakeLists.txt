# Host tests of control_loop (see test/EsppTest.cmake and test/README.md); the
# virtual device (../virtual) is tested natively here too.
espp_add_component_test(control_loop_host_test DOCTEST
  SOURCES control_loop_host_test.cpp ../../plant/src/plant.cpp
  INCLUDES ../virtual)
