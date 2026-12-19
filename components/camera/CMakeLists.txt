# The capture backend depends on the chip:
# - ESP32-P4: esp_video (the V4L2 capture framework: MIPI-CSI receiver + ISP)
#   and esp_cam_sensor (the sensor drivers it probes);
# - ESP32 / ESP32-S3: esp32-camera (DVP capture and its sensor drivers).
# esp_driver_i2c: the SCCB bus handle in the public Config.
if(IDF_TARGET STREQUAL "esp32p4")
  set(CAMERA_BACKEND_SRCS "src/camera_v4l2.cpp")
  set(CAMERA_BACKEND_REQUIRES esp_video esp_cam_sensor)
else()
  set(CAMERA_BACKEND_SRCS "src/camera_esp32_camera.cpp")
  set(CAMERA_BACKEND_REQUIRES esp32-camera)
endif()

idf_component_register(
  INCLUDE_DIRS "include"
  SRCS "src/camera.cpp" ${CAMERA_BACKEND_SRCS}
  REQUIRES base_component task esp_driver_gpio esp_driver_i2c esp_timer ${CAMERA_BACKEND_REQUIRES}
  REQUIRED_IDF_TARGETS "esp32" "esp32s3" "esp32p4"
)
