# Host tests of FileSystem's listing and removal (see test/EsppTest.cmake and
# test/README.md). On a host FileSystem works on the host's file system.
espp_add_component_test(file_system_host_test DOCTEST
  SOURCES file_system_host_test.cpp ${ESPP_ROOT}/components/file_system/src/file_system.cpp)
