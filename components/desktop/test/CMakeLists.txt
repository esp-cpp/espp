# Host tests of the desktop codec and model (see test/EsppTest.cmake). The test
# has its own main(): `desktop_host_test --gen` rewrites desktop_vectors.txt.
espp_add_component_test(desktop_host_test DOCTEST_CUSTOM_MAIN SOURCES desktop_host_test.cpp)
