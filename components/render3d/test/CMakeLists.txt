# Host tests of render3d (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(render3d_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
# The same with vertex numbers of 16 bits, as a microcontroller has them.
espp_add_component_test(render3d_16_bit_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300)
target_compile_definitions(render3d_16_bit_host_test PRIVATE ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER)
