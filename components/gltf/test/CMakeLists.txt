# Host tests of gltf (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(gltf_host_test
  DOCTEST
  SOURCES gltf_host_test.cpp ../src/gltf.cpp ../src/cgltf.cpp ../../png/src/png.cpp
          ../../render3d/src/render3d.cpp
  INCLUDES ../detail/cgltf)
# The same with vertex numbers of 16 bits, as a microcontroller has them.
espp_add_component_test(gltf_16_bit_host_test
  DOCTEST
  SOURCES gltf_host_test.cpp ../src/gltf.cpp ../src/cgltf.cpp ../../png/src/png.cpp
          ../../render3d/src/render3d.cpp
  INCLUDES ../detail/cgltf)
target_compile_definitions(gltf_16_bit_host_test PRIVATE ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER)
