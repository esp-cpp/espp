# Host tests of the JSON for the page of the provisioning (see test/EsppTest.cmake).
espp_add_component_test(provisioning_host_test DOCTEST SOURCES provisioning_host_test.cpp
                        INCLUDES ../src)
