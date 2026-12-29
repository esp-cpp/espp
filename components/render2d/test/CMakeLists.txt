# Host tests of render2d (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(render2d_host_test DOCTEST SOURCES render2d_host_test.cpp ../src/render2d.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
