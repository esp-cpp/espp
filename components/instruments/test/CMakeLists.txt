# Host tests of instruments (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(instruments_host_test
  DOCTEST
  SOURCES instruments_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../../render2d/test)
