# Host tests of control_loop (see test/EsppTest.cmake and test/README.md); the
# virtual devices (../virtual) are tested natively here too.
espp_add_component_test(control_loop_host_test DOCTEST
  SOURCES control_loop_host_test.cpp ../../plant/src/plant.cpp
  INCLUDES ../virtual)
espp_add_component_test(drive_host_test DOCTEST
  SOURCES drive_host_test.cpp ../../plant/src/plant.cpp
          ../../trajectory_planner/src/trajectory_planner.cpp ../../timer/src/timer.cpp
  INCLUDES ../virtual)
