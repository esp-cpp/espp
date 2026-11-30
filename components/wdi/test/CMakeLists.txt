# Host tests of wdi (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(wdi_device_host_test DOCTEST SOURCES wdi_device_host_test.cpp)
# wdi_hid_host_test is still a standalone main() test, to convert next
espp_add_component_test(wdi_hid_host_test SOURCES wdi_hid_host_test.cpp)
espp_add_component_test(wdi_host_host_test DOCTEST SOURCES wdi_host_host_test.cpp)
espp_add_component_test(wdi_protocol_host_test DOCTEST SOURCES wdi_protocol_host_test.cpp)
