# Host tests of the input_drivers component (see test/EsppTest.cmake), with the few
# functions of LVGL that it calls in fake_lvgl/.
espp_add_component_test(input_drivers_host_test DOCTEST SOURCES input_drivers_host_test.cpp
                        INCLUDES fake_lvgl)
