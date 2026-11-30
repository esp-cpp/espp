# Host tests of hid-rp (see test/EsppTest.cmake and test/README.md).
espp_add_component_test(hid_rp_3dconnexion_host_test
  DOCTEST
  SOURCES hid_rp_3dconnexion_host_test.cpp)
espp_add_component_test(hid_rp_gamepad_host_test DOCTEST SOURCES hid_rp_gamepad_host_test.cpp)
espp_add_component_test(hid_rp_report_map_host_test DOCTEST SOURCES hid_rp_report_map_host_test.cpp)
espp_add_component_test(hid_rp_reports_host_test DOCTEST SOURCES hid_rp_reports_host_test.cpp)
espp_add_component_test(hid_rp_rumble_host_test DOCTEST SOURCES hid_rp_rumble_host_test.cpp)
