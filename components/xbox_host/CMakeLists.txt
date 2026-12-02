idf_component_register(
  INCLUDE_DIRS "include"
  SRC_DIRS "src"
  # usb: the USB Host Library (the built-in one before ESP-IDF 6, the esp-usb
  # registry component from 6.0); gamepad_map: GamepadState / RumbleState;
  # xinput: the X-Input wire format
  REQUIRES base_component gamepad_map task usb xinput
)
