# Host tests of espp::LedStrip: the frame its write function receives (see
# test/EsppTest.cmake and test/README.md). include/ holds a host stand-in for
# ESP-IDF's esp_heap_caps.h, which led_strip.hpp includes for its optional DMA
# allocation.
espp_add_component_test(led_strip_host_test DOCTEST
  SOURCES led_strip_host_test.cpp ../src/led_strip.cpp
    ${ESPP_ROOT}/components/color/src/color.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/include)

# LedStrip::show() logs its frame with fmt's range formatter, whose header
# trips MSVC's unreachable-code warning (C4702, an error under /WX)
if(MSVC)
  target_compile_options(led_strip_host_test PRIVATE /wd4702)
endif()
