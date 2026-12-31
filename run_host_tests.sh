#!/usr/bin/env bash
# Builds and runs every component host test (components/**/test/*.cpp), every
# web-tool node test (components/*/web/test/*_test.js) and the pure-python
# component packages' host tests (components/*/python/tests/test_*_host.py) on
# this machine.
#
# The C++ tests are built and run through the CMake project in test/ (see
# test/CMakeLists.txt): one executable per test, registered with ctest, all
# with C++23 and warnings as errors.
#
#   ./run_host_tests.sh              # everything
#   ./run_host_tests.sh wdi          # only tests matching "wdi" (a C++ test's
#                                    # name, a web or python test's path)
#   CXX=clang++ BUILD_DIR=build/host_tests_clang ./run_host_tests.sh
#                                    # another compiler (in its own build dir)
#   ./run_host_tests.sh --no-web     # skip the node tests
#   ./run_host_tests.sh --no-python  # skip the python package tests
#   PYTHON=python3.12 ./run_host_tests.sh
#
# Needs cmake, the fmt, alpaca, hid-rp, magic_enum, cgltf and doctest submodules
# (git submodule update --init components/format/detail/fmt
#  components/serialization/detail/alpaca components/hid-rp/detail/hid-rp
#  components/state_machine/detail/magic_enum components/gltf/detail/cgltf
#  external/doctest), node for the web tests, and python 3 for the python package tests.
set -uo pipefail

cd "$(dirname "$0")"
BUILD="${BUILD_DIR:-build/host_tests}"
# the build configuration (multi-config generators such as Visual Studio need it)
CONFIG="${CONFIG:-Debug}"
RUN_WEB=1
RUN_PYTHON=1
PYTHON="${PYTHON:-python3}"
FILTER=""
for arg in "$@"; do
  case "$arg" in
    --no-web) RUN_WEB=0 ;;
    --no-python) RUN_PYTHON=0 ;;
    *) FILTER="$arg" ;;
  esac
done
mkdir -p "$BUILD"

JOBS="$(getconf _NPROCESSORS_ONLN 2> /dev/null || nproc 2> /dev/null || echo 4)"
passed=()
failed=()

# C++: configure once (cmake picks the compiler from $CXX on the first
# configure), build, then run the matching tests with ctest.
if ! cmake -S test -B "$BUILD" > "$BUILD/configure.log" 2>&1; then
  echo "FAIL (configure) test/CMakeLists.txt"
  sed 's/^/    /' "$BUILD/configure.log" | tail -40
  failed+=("C++ tests (configure)")
else
  cxx="$(sed -nE 's/^CMAKE_CXX_COMPILER:[A-Z]+=(.*)/\1/p' "$BUILD/CMakeCache.txt" | head -1)"
  echo "compiler: $("$cxx" --version 2> /dev/null | head -1 || true) ($cxx)"
  if ! cmake --build "$BUILD" --config "$CONFIG" -j "$JOBS" > "$BUILD/build.log" 2>&1; then
    echo "FAIL (build) C++ tests"
    grep -E "error|Error|warning C[0-9]" "$BUILD/build.log" | sed 's/^/    /' | head -80
    failed+=("C++ tests (build)")
  fi
  ctest_filter=()
  [[ -n "$FILTER" ]] && ctest_filter=(-R "$FILTER")
  # shellcheck disable=SC2068
  ctest_count="$(ctest --test-dir "$BUILD" -C "$CONFIG" -N ${ctest_filter[@]+"${ctest_filter[@]}"} |
    sed -nE 's/^Total Tests: ([0-9]+)/\1/p')"
  if [[ "${ctest_count:-0}" -gt 0 ]]; then
    ctest --test-dir "$BUILD" -C "$CONFIG" -j "$JOBS" --output-on-failure \
      ${ctest_filter[@]+"${ctest_filter[@]}"} > "$BUILD/ctest.log" 2>&1
    while IFS= read -r line; do
      name="$(sed -nE 's/^ *[0-9]+\/[0-9]+ Test +#[0-9]+: ([^ ]+) .*/\1/p' <<< "$line")"
      [[ -z "$name" ]] && continue
      if [[ "$line" == *" Passed "* ]]; then
        echo "PASS $name"
        passed+=("$name")
      else
        echo "FAIL $name"
        failed+=("$name")
      fi
    done < "$BUILD/ctest.log"
    if [[ ${#failed[@]} -gt 0 ]]; then
      echo "    (ctest output, with each failing test's log: $BUILD/ctest.log)"
      # (without the lines of those that passed, and the table of times, which is longer than most
      # of what a failing test says)
      grep -vE "^ *([0-9]+/[0-9]+ Test .* Passed |Start +[0-9]+:)" "$BUILD/ctest.log" |
        sed -e '/^Label Time Summary/,/^Total Test time/d' -e 's/^/    /' | tail -100
    fi
  fi
fi

if [[ "$RUN_WEB" == 1 ]]; then
  if ! command -v node > /dev/null; then
    echo "node not found: skipping the web tests (pass --no-web to silence this)"
    failed+=("web tests (no node)")
  else
    echo "node: $(node --version)"
    while IFS= read -r test; do
      [[ -n "$FILTER" && "$test" != *"$FILTER"* ]] && continue
      log="$BUILD/$(basename "$test" .js).log"
      if node "$test" > "$log" 2>&1; then
        echo "PASS $test"
        passed+=("$test")
      else
        echo "FAIL $test"
        sed 's/^/    /' "$log" | tail -40
        failed+=("$test")
      fi
    done < <(find components -path '*/web/test/*_test.js' | sort)
  fi
fi

if [[ "$RUN_PYTHON" == 1 ]]; then
  if ! command -v "$PYTHON" > /dev/null; then
    echo "$PYTHON not found: skipping the python tests (pass --no-python to silence this)"
    failed+=("python tests (no $PYTHON)")
  else
    echo "python: $("$PYTHON" --version 2>&1)"
    while IFS= read -r test; do
      [[ -n "$FILTER" && "$test" != *"$FILTER"* ]] && continue
      log="$BUILD/$(basename "$test" .py).log"
      if "$PYTHON" "$test" > "$log" 2>&1; then
        echo "PASS $test"
        passed+=("$test")
      else
        echo "FAIL $test"
        sed 's/^/    /' "$log" | tail -40
        failed+=("$test")
      fi
    done < <(find components -path '*/python/tests/test_*_host.py' | sort)
  fi
fi

echo
echo "${#passed[@]} passed, ${#failed[@]} failed"
# (the ${x[@]+...} form: bash 3.2, macOS's /bin/bash, calls an empty array unbound under set -u)
for f in ${failed[@]+"${failed[@]}"}; do echo "  FAILED: $f"; done
if [[ ${#passed[@]} -eq 0 && ${#failed[@]} -eq 0 ]]; then
  echo "no tests matched${FILTER:+ \"$FILTER\"}"
  exit 1
fi
[[ ${#failed[@]} -eq 0 ]]
