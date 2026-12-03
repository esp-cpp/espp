#pragma once

// Make a crashing pc test say why, and keep its log. ctest pipes a test's
// output, so the C runtime buffers it fully - and a fail-fast abort (on Windows
// exit code 0xc0000409: abort(), std::terminate, a CRT invalid-parameter check)
// ends the process before that buffer is flushed, leaving no output at all.
// Call install_crash_diagnostics() first thing in main().

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>

#if defined(_WIN32)
#include <stdlib.h>
#endif

#include <csignal>

inline void install_crash_diagnostics() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  std::setvbuf(stderr, nullptr, _IONBF, 0);
  std::set_terminate([] {
    if (auto e = std::current_exception()) {
      try {
        std::rethrow_exception(e);
      } catch (const std::exception &ex) {
        std::fprintf(stderr, "\n*** std::terminate: uncaught exception: %s\n", ex.what());
      } catch (...) {
        std::fprintf(stderr, "\n*** std::terminate: uncaught non-std exception\n");
      }
    } else {
      std::fprintf(stderr, "\n*** std::terminate called without an exception\n");
    }
    std::abort();
  });
  std::signal(SIGABRT, [](int) {
    std::fputs("\n*** abort() called\n", stderr);
    std::_Exit(3);
  });
#if defined(_WIN32)
  _set_invalid_parameter_handler([](const wchar_t *expression, const wchar_t *function,
                                    const wchar_t *file, unsigned int line, uintptr_t) {
    std::fprintf(stderr, "\n*** CRT invalid parameter: %ls in %ls (%ls:%u)\n",
                 expression ? expression : L"?", function ? function : L"?", file ? file : L"?",
                 line);
    std::_Exit(4);
  });
#endif
}
