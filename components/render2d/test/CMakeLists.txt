# Host tests of render2d (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(render2d_host_test DOCTEST SOURCES render2d_host_test.cpp ../src/render2d.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
espp_add_component_test(canvas_host_test DOCTEST SOURCES canvas_host_test.cpp ../src/render2d.cpp
  TIMEOUT 300) # for the sanitizers
espp_add_component_test(font_host_test DOCTEST SOURCES font_host_test.cpp ../src/render2d.cpp
  TIMEOUT 300) # for the sanitizers
# The table of the pinball example (../pinball_example), and how the ball moves on it.
espp_add_component_test(pinball_host_test
  DOCTEST
  SOURCES pinball_host_test.cpp ../pinball_example/main/table.cpp ../src/render2d.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../pinball_example/main
  TIMEOUT 300) # for the sanitizers

espp_add_component_test(raster_host_test DOCTEST SOURCES raster_host_test.cpp)
# With optimization, compilers for an ESP32-S3 fuse a multiplication and an addition in one place and
# not in another. Have it so here as well: an x86 computer does that only when it is told to.
if(NOT MSVC)
  include(CheckCXXSourceRuns)
  set(CMAKE_REQUIRED_FLAGS "-mfma")
  check_cxx_source_runs("int main() { volatile float two = 2; return __builtin_fmaf(two, two, two) == 6 ? 0 : 1; }"
    ESPP_HOST_HAS_FMA)
  unset(CMAKE_REQUIRED_FLAGS)
  target_compile_options(raster_host_test PRIVATE -O2 -ffp-contract=fast $<$<BOOL:${ESPP_HOST_HAS_FMA}>:-mfma>)
endif()
espp_add_component_test(widgets_host_test DOCTEST SOURCES widgets_host_test.cpp)
espp_add_component_test(instruments_host_test DOCTEST SOURCES instruments_host_test.cpp)
