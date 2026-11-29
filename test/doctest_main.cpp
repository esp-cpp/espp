// doctest's main(), linked into every host test written with doctest (see
// test/EsppTest.cmake). Run a test binary with --help for its options, e.g.
// -tc="crc32*" to run matching test cases, -s to show passing checks, or
// --reporters=junit --out=results.xml for CI.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>
