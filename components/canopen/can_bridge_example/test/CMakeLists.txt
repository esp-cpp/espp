# Host test of the can_bridge example's simulated CANopen node (see
# test/EsppTest.cmake). The node lives in the example's main/ directory.
espp_add_component_test(simulated_node_host_test
  DOCTEST
  SOURCES simulated_node_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../main)
# Its wire protocol (main/can_bridge_protocol.hpp) and the golden vectors the
# web apps' CAN bridge codec is checked against.
espp_add_component_test(can_bridge_protocol_host_test
  DOCTEST
  SOURCES can_bridge_protocol_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../main)
# SDO conversations with the simulated node, which the DS402 panel's SDO codec
# is checked against.
espp_add_component_test(sdo_vectors_host_test
  DOCTEST
  SOURCES sdo_vectors_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../main)
# The virtual CAN bridge (../virtual): the bridge's protocol side on a manual
# simulated bus, as the web apps' "virtual device" runs it (in WebAssembly).
espp_add_component_test(virtual_can_bridge_host_test
  DOCTEST
  SOURCES virtual_can_bridge_host_test.cpp
  INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/../main ${CMAKE_CURRENT_SOURCE_DIR}/../virtual)
