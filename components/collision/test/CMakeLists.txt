# Host tests of collision (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(collision_host_test DOCTEST SOURCES collision_host_test.cpp
  TIMEOUT 300) # for the sanitizers, which take a lot longer
espp_add_component_test(contacts_host_test DOCTEST SOURCES contacts_host_test.cpp TIMEOUT 300)
