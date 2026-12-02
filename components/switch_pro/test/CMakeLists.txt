# Host tests of switch_pro (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(switch_pro_host_test DOCTEST
  SOURCES switch_pro_host_test.cpp ${ESPP_ROOT}/components/switch_pro/src/switch_pro_host.cpp)
