// The target test on a board: QEMU has only an ESP32 for it, and an ESP32-S3 turns the bytes of the
// pixels round with its vector instructions. It needs nothing but the chip.
#include "../target_test/render3d_target_test.cpp"
