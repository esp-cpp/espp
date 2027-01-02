# Host tests of the ping component (see test/EsppTest.cmake). fake_idf/ has what it
# uses of ESP-IDF and of the cli component: a simulated esp_ping, without a network.
if(NOT WIN32)
  espp_add_component_test(ping_host_test DOCTEST SOURCES ping_host_test.cpp ../src/ping.cpp
                          INCLUDES fake_idf)
endif()
