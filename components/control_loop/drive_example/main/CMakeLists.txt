idf_component_register(
  SRC_DIRS "."
  INCLUDE_DIRS "."
  REQUIRES control_loop trajectory_planner usb_device dispatcher stream_frame task timer logger coredump monitor ota system espcoredump)
