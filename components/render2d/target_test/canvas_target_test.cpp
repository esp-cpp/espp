// And those of the canvas that draws with a renderer. Not on an ESP32, as there is not enough
// memory for them along with the tests of all other components.
#include <sdkconfig.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#include "../test/canvas_host_test.cpp"
#endif
