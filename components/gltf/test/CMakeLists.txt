# Host tests of gltf (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(gltf_host_test
  DOCTEST
  SOURCES gltf_host_test.cpp ../src/gltf.cpp ../src/cgltf.cpp ../../png/src/png.cpp
          ../../render3d/src/render3d.cpp
  INCLUDES ../detail/cgltf)
