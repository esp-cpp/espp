# Host tests of the sockets, over the loopback interface (see test/EsppTest.cmake).
set(sources ../src/socket.cpp ../src/udp_socket.cpp)
# only the test itself is held to the warnings of the tests
set_source_files_properties(${sources} PROPERTIES COMPILE_OPTIONS "$<IF:$<BOOL:${MSVC}>,/w,-w>")
espp_add_component_test(udp_socket_host_test DOCTEST SOURCES udp_socket_host_test.cpp ${sources})
if(WIN32)
  target_link_libraries(udp_socket_host_test PRIVATE ws2_32)
endif()
