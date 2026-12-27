# Host tests of render3d (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(render3d_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
