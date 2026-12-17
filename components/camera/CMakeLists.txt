# esp_video: the V4L2 capture framework (MIPI-CSI receiver + ISP);
# esp_cam_sensor: the sensor drivers it probes; esp_driver_i2c: the SCCB bus
# handle in the public Config.
idf_component_register(
  INCLUDE_DIRS "include"
  SRC_DIRS "src"
  REQUIRES base_component task esp_driver_gpio esp_driver_i2c esp_timer esp_video esp_cam_sensor
  REQUIRED_IDF_TARGETS "esp32p4"
)
