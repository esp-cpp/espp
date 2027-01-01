# Host tests of the runqueue component (see test/EsppTest.cmake).
espp_add_component_test(runqueue_host_test DOCTEST SOURCES runqueue_host_test.cpp ../src/runqueue.cpp)
