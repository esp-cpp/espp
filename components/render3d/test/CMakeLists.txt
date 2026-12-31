# Host tests of render3d (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(render3d_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
# The same with vertex numbers of 16 bits, as a microcontroller has them.
espp_add_component_test(render3d_16_bit_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300)
target_compile_definitions(render3d_16_bit_host_test PRIVATE ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER)
# And without the loops for the color of light on textures (../Kconfig).
espp_add_component_test(render3d_gray_light_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300)
target_compile_definitions(render3d_gray_light_host_test PRIVATE ESPP_RENDER3D_GRAY_LIGHT_ON_TEXTURES)
# And with lines in parts, as on an ESP32-S3, which does some things to eight pixels at a time.
espp_add_component_test(render3d_in_parts_host_test DOCTEST SOURCES render3d_host_test.cpp ../src/render3d.cpp
  TIMEOUT 300)
target_compile_definitions(render3d_in_parts_host_test PRIVATE ESPP_RENDER3D_IN_PARTS)
# The room of the crates example (../crates_example), and how a finger moves what is in it.
espp_add_component_test(crates_host_test
  DOCTEST
  SOURCES crates_host_test.cpp ../crates_example/main/world.cpp ../crates_example/main/room.cpp
          ../crates_example/main/effects.cpp ../src/render3d.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../crates_example/main
  TIMEOUT 300) # for the sanitizers
# The Scene Lab's C++ side (../console), which the web app runs in WebAssembly, with the functions
# that the page calls.
espp_add_component_test(scene_lab_host_test
  DOCTEST
  SOURCES scene_lab_host_test.cpp flat_lab_host_test.cpp ../console/scene_lab.cpp
          ../console/flat_lab.cpp ../console/scene_lab_wasm.cpp ../crates_example/main/world.cpp
          ../crates_example/main/room.cpp ../crates_example/main/effects.cpp ../src/render3d.cpp
          ../../render2d/src/render2d.cpp ../../render2d/pinball_example/main/table.cpp
          ../../dirty_regions/src/dirty_regions.cpp ../../gltf/src/gltf.cpp ../../gltf/src/cgltf.cpp
          ../../png/src/png.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../console ${CMAKE_CURRENT_SOURCE_DIR}/../crates_example/main
           ../../render2d/pinball_example/main ../../render2d/example/main ../../gltf/src
           ../../gltf/detail/cgltf
  TIMEOUT 300) # for the sanitizers
