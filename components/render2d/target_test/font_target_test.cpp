// And those of fonts with letters of different sizes. Not on an ESP32, as there is not enough
// memory for them along with the tests of all other components.
#include <sdkconfig.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#include "../test/font_host_test.cpp"
#endif
