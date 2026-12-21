idf_component_register(
  INCLUDE_DIRS "include"
  REQUIRES base_component adrc dispatcher drive_kinematics pid plant stream_frame telemetry
           trajectory_planner)
