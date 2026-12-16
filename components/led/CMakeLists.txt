idf_component_register(
  INCLUDE_DIRS "include"
  SRC_DIRS "src"
  REQUIRES base_component driver esp_driver_ledc task
  PRIV_REQUIRES esp_driver_gpio esp_timer)
