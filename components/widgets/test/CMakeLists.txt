# Host tests of widgets (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(widgets_host_test
  DOCTEST
  SOURCES widgets_host_test.cpp ../../render2d/src/render2d.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../../render2d/test)
