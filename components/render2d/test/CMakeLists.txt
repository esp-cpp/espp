# Host tests of render2d (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(render2d_host_test DOCTEST SOURCES render2d_host_test.cpp ../src/render2d.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
# The table of the pinball example (../pinball_example), and how the ball moves on it.
espp_add_component_test(pinball_host_test
  DOCTEST
  SOURCES pinball_host_test.cpp ../pinball_example/main/table.cpp ../src/render2d.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../pinball_example/main
  TIMEOUT 300) # for the sanitizers

espp_add_component_test(raster_host_test DOCTEST SOURCES raster_host_test.cpp)
espp_add_component_test(widgets_host_test DOCTEST SOURCES widgets_host_test.cpp)
espp_add_component_test(instruments_host_test DOCTEST SOURCES instruments_host_test.cpp)
