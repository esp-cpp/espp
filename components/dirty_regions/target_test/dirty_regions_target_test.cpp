// The host tests, on a board. An ESP32-S3 works out the checksums and turns the bytes of the pixels
// round with its vector instructions, which an ESP32 in QEMU does not have. So run this on a board
// with one after a change there:
//   idf.py -C test/target -B <build> -DSDKCONFIG=<build>/sdkconfig -DIDF_TARGET=esp32s3
//     -DESPP_TARGET_TESTS=dirty_regions flash monitor
#include "../test/dirty_regions_host_test.cpp"
