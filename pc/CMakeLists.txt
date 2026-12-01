# 3.24+ for the $<LINK_LIBRARY:WHOLE_ARCHIVE,...> generator expression used
# below (portable whole-archive linking across GNU ld / Apple / MSVC).
cmake_minimum_required (VERSION 3.24)

# Enable CXX at the top level so find_package(espp) -> find_dependency(Threads)
# (FindThreads needs an enabled C/CXX language) resolves. Individual tests still
# declare their own project()/name inside GEN_TESTS below.
project(espp_pc_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)

# Consume the INSTALLED espp package. Configure with
#   -DCMAKE_PREFIX_PATH=<espp install prefix>
# where <espp install prefix> is where `cmake --install` put espp (see
# ../lib/build.sh, which installs into <repo>/install). The exported espp::espp
# target already carries its include dirs, C++23 requirement, and PUBLIC system
# libraries (pthread, or ws2_32/winmm/iphlpapi on Windows), so nothing else is
# needed here.
find_package(espp REQUIRED)

# Every test here links the WHOLE espp::espp archive (below), so the full espp
# package — headers AND compiled objects like Logger — is guaranteed available.
# Declare that to the tests explicitly: pc/tests/odrive_native_golden.cpp keys
# its espp::OdriveNative wrapper section off this (the minimal interop-harness
# build of the same file gets no define and falls back to header detection).
add_compile_definitions(ODRIVE_GOLDEN_HAS_ESPP_LIB=1)

# Every test is registered with ctest and labelled:
#   unit     runs on its own, no peer needed (`ctest -L unit`); `network` also
#            marks the ones that use UDP / multicast on the loopback
#   interop  needs a ROS 2 / FastDDS / CycloneDDS peer (rtps/interop runs them)
#   demo     an example that prints rather than checks (always exits 0), or
#            interactive (cli)
#   timing   checks wall-clock timings, so it is not reliable on a shared runner
#            (trajectory_planner: see test/README.md)
enable_testing()
function(espp_pc_test_labels out_var name)
  if(name MATCHES "interop")
    set(labels interop network)
  elseif(name MATCHES "^(cli|task|timer|udp_client|udp_server|file_system)$")
    set(labels demo)
  elseif(name STREQUAL "trajectory_planner")
    set(labels timing)
  elseif(name MATCHES "^(rtps_|socket_reactor$)")
    set(labels unit network)
  else()
    set(labels unit)
  endif()
  set(${out_var} "${labels}" PARENT_SCOPE)
endfunction()

# Tests that drive the RTPS stack with raw POSIX sockets (sys/socket.h,
# unistd.h, sys/time.h) as a hand-written peer: they build on Linux and macOS
# only. They are `network` tests, which the Windows CI job does not run.
set(ESPP_PC_POSIX_ONLY_TESTS
  rtps_acknack_coalescing
  rtps_acknack_heartbeat_reply
  rtps_nack_frag
  rtps_service_reply_waits_for_reader)

MACRO(GEN_TESTS curdir)
  # get test files
  FILE(GLOB tests RELATIVE ${curdir} ${curdir}/tests/*.cpp)
  # create test executables
  FOREACH(test_file ${tests})
    get_filename_component(TEST_NAME ${test_file} NAME_WE)
    if(WIN32 AND TEST_NAME IN_LIST ESPP_PC_POSIX_ONLY_TESTS)
      continue()
    endif()
    project(${TEST_NAME}
      LANGUAGES CXX
      VERSION 1.0.0
    )
    # settings for Windows / MSVC
    if(MSVC)
      add_compile_options(/utf-8 /D_USE_MATH_DEFINES /bigobj)
      # windows.h (pulled in by the socket and cli headers) must not define
      # the min / max macros (NOMINMAX), which break std::numeric_limits<T>::max()
      # and std::min, nor wingdi.h's ERROR (NOGDI), which breaks
      # Logger::Verbosity::ERROR when windows.h comes after logger.hpp's #undef.
      add_definitions(-D_CRT_SECURE_NO_WARNINGS -DNOMINMAX -DNOGDI)
    endif()
    add_executable(${TEST_NAME} ${test_file})

    # Link the WHOLE archive so global-ctor / registration code is not stripped
    # from the static library -- e.g. the Windows timer-period adjustment in
    # espp.hpp, which otherwise gets dropped and caps the timer at ~64 Hz. The
    # $<LINK_LIBRARY:WHOLE_ARCHIVE,...> genex expands to the correct per-platform
    # flags around espp::espp only (GNU: -Wl,--whole-archive/--no-whole-archive,
    # Apple: -force_load, MSVC: /WHOLEARCHIVE), and pulls in the target's PUBLIC
    # usage requirements (includes, C++23, system libs) too.
    target_link_libraries(${TEST_NAME}
      PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,espp::espp>")

    espp_pc_test_labels(test_labels ${TEST_NAME})
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
    # a generous timeout: the sanitizer builds run these several times slower
    set_tests_properties(${TEST_NAME} PROPERTIES LABELS "${test_labels}" TIMEOUT 300)
  ENDFOREACH()
ENDMACRO()

GEN_TESTS(${CMAKE_CURRENT_SOURCE_DIR})
