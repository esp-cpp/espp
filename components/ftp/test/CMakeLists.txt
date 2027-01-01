# Host tests of the FTP server, with a client that talks to it over the loopback
# interface (see test/EsppTest.cmake).
set(sources
  ../../file_system/src/file_system.cpp
  ../../socket/src/socket.cpp
  ../../socket/src/tcp_socket.cpp)
if(NOT MSVC)
  # only the test itself is held to the warnings of the tests
  set_source_files_properties(${sources} PROPERTIES COMPILE_OPTIONS "-w")
endif()
espp_add_component_test(ftp_host_test DOCTEST SOURCES ftp_host_test.cpp ${sources})
if(WIN32)
  target_link_libraries(ftp_host_test PRIVATE ws2_32)
endif()
