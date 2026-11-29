#!/usr/bin/env bash
# Builds and runs every component host test (components/**/test/*.cpp), every
# web-tool node test (components/*/web/test/*_test.js) and the pure-python
# component packages' host tests (components/*/python/tests/test_*_host.py) on
# this machine.
#
# Each C++ test is a standalone program (exit 0 = pass). They are all built
# the same way: C++23, warnings as errors, every component's include/ on the
# include path, and the few component sources they need (logger, task) linked
# from a small static library, so a test only pulls in what it uses.
#
#   ./run_host_tests.sh              # everything
#   ./run_host_tests.sh wdi          # only tests whose path contains "wdi"
#   CXX=clang++ ./run_host_tests.sh  # another compiler
#   ./run_host_tests.sh --no-web     # skip the node tests
#   ./run_host_tests.sh --no-python  # skip the python package tests
#   PYTHON=python3.12 ./run_host_tests.sh
#
# Needs the fmt, alpaca, hid-rp and magic_enum submodules
# (git submodule update --init components/format/detail/fmt
#  components/serialization/detail/alpaca components/hid-rp/detail/hid-rp
#  components/state_machine/detail/magic_enum), node for the web tests, and
# python 3 for the python package tests.
set -uo pipefail

cd "$(dirname "$0")"
CXX="${CXX:-c++}"
BUILD="${BUILD_DIR:-build/host_tests}"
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

CXXFLAGS=(-std=c++23 -O1 -g -Wall -Wextra -Werror -Wno-comment)
INCLUDES=()
for d in components/*/include; do INCLUDES+=(-I "$d"); done
INCLUDES+=(
  -isystem components/format/detail/fmt/include
  -isystem components/serialization/detail/alpaca/include
  -isystem components/hid-rp/detail/hid-rp/hid-rp
  -isystem components/state_machine/detail/magic_enum/include
)
# Extra include directories a test needs beyond every component's include/.
extra_includes() {
  case "$1" in
    components/canopen/can_bridge_example/test/*) echo "-I components/canopen/can_bridge_example/main" ;;
  esac
}

# The component sources tests link against, built once.
SUPPORT_SRCS=(components/logger/src/logger.cpp components/task/src/task.cpp)
LIB="$BUILD/libhost_test_support.a"
objs=()
for src in "${SUPPORT_SRCS[@]}"; do
  obj="$BUILD/$(basename "$src" .cpp).o"
  "$CXX" "${CXXFLAGS[@]}" "${INCLUDES[@]}" -c "$src" -o "$obj" || exit 1
  objs+=("$obj")
done
rm -f "$LIB"
ar rcs "$LIB" "${objs[@]}" || exit 1

passed=()
failed=()

echo "compiler: $("$CXX" --version | head -1)"
while IFS= read -r test; do
  [[ -n "$FILTER" && "$test" != *"$FILTER"* ]] && continue
  name="$(basename "$test" .cpp)"
  exe="$BUILD/$name"
  log="$BUILD/$name.log"
  # shellcheck disable=SC2046
  if ! "$CXX" "${CXXFLAGS[@]}" "${INCLUDES[@]}" $(extra_includes "$test") "$test" "$LIB" \
      -lpthread -o "$exe" > "$log" 2>&1; then
    echo "FAIL (build) $test"
    sed 's/^/    /' "$log" | head -40
    failed+=("$test (build)")
    continue
  fi
  if (cd "$(dirname "$test")" && "$OLDPWD/$exe") >> "$log" 2>&1; then
    echo "PASS $test"
    passed+=("$test")
  else
    echo "FAIL $test"
    sed 's/^/    /' "$log" | tail -40
    failed+=("$test")
  fi
done < <(find components -path '*/detail' -prune -o -path '*/test/*.cpp' -print | sort)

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
