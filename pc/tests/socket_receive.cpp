// Steady-state receive must not touch the heap: no allocation per datagram /
// stream event on UdpSocket::receive, TcpSocket::receive, the UdpSocket receive
// task, or the SocketReactor's UDP / TCP dispatch (reactor loop + pool worker).
// On a tight embedded heap a per-datagram allocation fails under fragmentation,
// and with C++ exceptions off a failed `new` aborts the chip (issue #969).
//
// Every operator new in this program is counted. Threads that only generate
// traffic (the test thread's sends) mark themselves exempt, so a window counts
// exactly what the receive side allocates. Exit code 0 on full pass, 1 on any
// failure.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "crash_diagnostics.hpp"
#include "socket_reactor.hpp"
#include "tcp_socket.hpp"
#include "udp_socket.hpp"

using namespace std::chrono_literals;
using ByteVector = std::vector<uint8_t>;

// ---------------------------------------------------------------------------
// Allocation counting
// ---------------------------------------------------------------------------
namespace alloc_count {
std::atomic<bool> enabled{false}; ///< count process-wide (non-exempt threads)
std::atomic<std::size_t> total{0};
thread_local std::size_t this_thread = 0; ///< always counted, per thread
thread_local bool exempt = false;         ///< traffic generators set this

inline void record() noexcept {
  ++this_thread;
  if (!exempt && enabled.load(std::memory_order_relaxed)) {
    total.fetch_add(1, std::memory_order_relaxed);
  }
}

/// Counts process-wide allocations while alive (excluding exempt threads).
struct Window {
  Window() {
    total = 0;
    enabled = true;
  }
  ~Window() { enabled = false; }
  std::size_t count() const { return total.load(); }
};

/// Marks the current thread exempt while alive.
struct Exempt {
  bool prev = exempt;
  Exempt() { exempt = true; }
  ~Exempt() { exempt = prev; }
};
} // namespace alloc_count

void *operator new(std::size_t n) {
  alloc_count::record();
  if (void *p = std::malloc(n ? n : 1)) {
    return p;
  }
  throw std::bad_alloc();
}
void *operator new[](std::size_t n) {
  alloc_count::record();
  if (void *p = std::malloc(n ? n : 1)) {
    return p;
  }
  throw std::bad_alloc();
}
void *operator new(std::size_t n, const std::nothrow_t &) noexcept {
  alloc_count::record();
  return std::malloc(n ? n : 1);
}
void *operator new[](std::size_t n, const std::nothrow_t &) noexcept {
  alloc_count::record();
  return std::malloc(n ? n : 1);
}
// The aligned forms too, so no allocation slips past the count. The block is
// over-allocated and the malloc'd pointer kept just before the aligned address.
static void *aligned_new(std::size_t n, std::align_val_t al) noexcept {
  alloc_count::record();
  const std::size_t alignment = std::max(static_cast<std::size_t>(al), sizeof(void *));
  void *raw = std::malloc(n + alignment + sizeof(void *));
  if (raw == nullptr) {
    return nullptr;
  }
  const auto base = reinterpret_cast<std::uintptr_t>(raw) + sizeof(void *);
  const auto aligned = (base + alignment - 1) & ~(static_cast<std::uintptr_t>(alignment) - 1);
  reinterpret_cast<void **>(aligned)[-1] = raw;
  return reinterpret_cast<void *>(aligned);
}
static void aligned_delete(void *p) noexcept {
  if (p != nullptr) {
    std::free(reinterpret_cast<void **>(p)[-1]);
  }
}
void *operator new(std::size_t n, std::align_val_t al) {
  if (void *p = aligned_new(n, al)) {
    return p;
  }
  throw std::bad_alloc();
}
void *operator new[](std::size_t n, std::align_val_t al) {
  if (void *p = aligned_new(n, al)) {
    return p;
  }
  throw std::bad_alloc();
}
void *operator new(std::size_t n, std::align_val_t al, const std::nothrow_t &) noexcept {
  return aligned_new(n, al);
}
void *operator new[](std::size_t n, std::align_val_t al, const std::nothrow_t &) noexcept {
  return aligned_new(n, al);
}
void operator delete(void *p, std::align_val_t) noexcept { aligned_delete(p); }
void operator delete[](void *p, std::align_val_t) noexcept { aligned_delete(p); }
void operator delete(void *p, std::size_t, std::align_val_t) noexcept { aligned_delete(p); }
void operator delete[](void *p, std::size_t, std::align_val_t) noexcept { aligned_delete(p); }
void operator delete(void *p, std::align_val_t, const std::nothrow_t &) noexcept {
  aligned_delete(p);
}
void operator delete[](void *p, std::align_val_t, const std::nothrow_t &) noexcept {
  aligned_delete(p);
}

void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t) noexcept { std::free(p); }
void operator delete(void *p, const std::nothrow_t &) noexcept { std::free(p); }
void operator delete[](void *p, const std::nothrow_t &) noexcept { std::free(p); }

// ---------------------------------------------------------------------------
namespace {
constexpr auto kLoopback = "127.0.0.1";
constexpr auto WARN = espp::Logger::Verbosity::WARN;
constexpr size_t kMaxDatagram = 1472; // what an MTU-1500 link delivers unfragmented
constexpr int kWarmup = 4;
constexpr int kMeasured = 100;

// A payload whose bytes encode its sequence number and length, so the receiver
// can check it without the test keeping (allocating) a copy.
ByteVector make_payload(int seq) {
  // sizes cycle through small, mid and the full buffer
  const size_t sizes[] = {1, 17, 200, 999, kMaxDatagram};
  const size_t n = sizes[seq % 5];
  ByteVector v(n);
  for (size_t i = 0; i < n; ++i) {
    v[i] = static_cast<uint8_t>(seq * 31 + i);
  }
  return v;
}

bool matches(const uint8_t *data, size_t size, int seq) {
  const size_t sizes[] = {1, 17, 200, 999, kMaxDatagram};
  if (size != sizes[seq % 5]) {
    return false;
  }
  for (size_t i = 0; i < size; ++i) {
    if (data[i] != static_cast<uint8_t>(seq * 31 + i)) {
      return false;
    }
  }
  return true;
}

template <typename Predicate> bool wait_until(Predicate &&pred, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(1ms);
  }
  return pred();
}
} // namespace

int main() {
  install_crash_diagnostics(); // keep the log, and say why, if the test crashes
  espp::Logger logger({.tag = "Socket receive test", .level = espp::Logger::Verbosity::INFO});
  int passed = 0;
  int total = 0;
  auto check = [&](bool condition, const std::string &desc) {
    ++total;
    if (condition) {
      ++passed;
      logger.info("  PASS: {}", desc);
    } else {
      logger.error("  FAIL: {}", desc);
    }
    return condition;
  };

  // -------------------------------------------------------------------------
  // 1. UdpSocket::receive into a reused vector: no allocation per datagram
  // -------------------------------------------------------------------------
  logger.info("--- UdpSocket::receive ---");
  {
    constexpr size_t port = 6311;
    espp::UdpSocket server({.log_level = WARN});
    check(server.bind({.port = port}), "bind the receiving socket");
    server.set_receive_timeout(1s);
    espp::UdpSocket client({.log_level = WARN});

    ByteVector data;
    espp::Socket::Info from;
    bool all_ok = true;
    std::size_t allocations = 0;
    for (int seq = 0; seq < kWarmup + kMeasured; ++seq) {
      {
        alloc_count::Exempt sending;
        client.send(make_payload(seq), {.ip_address = kLoopback, .port = port});
      }
      const auto before = alloc_count::this_thread;
      const bool ok = server.receive(kMaxDatagram, data, from);
      const auto used = alloc_count::this_thread - before;
      all_ok = all_ok && ok && matches(data.data(), data.size(), seq);
      if (seq >= kWarmup) {
        allocations += used;
      }
    }
    check(all_ok, "every datagram arrives intact, at its own size");
    check(data.capacity() >= kMaxDatagram, "the vector keeps the receive capacity");
    logger.info("  {} allocation(s) over {} receives", allocations, kMeasured);
    check(allocations == 0, "no allocation per receive once the vector has capacity");
  }

  // -------------------------------------------------------------------------
  // 2. SocketReactor UDP receiver: no allocation per datagram (reactor loop,
  //    pool dispatch, receive, callback)
  // -------------------------------------------------------------------------
  logger.info("--- SocketReactor UDP ---");
  {
    constexpr size_t port = 6312;
    espp::UdpSocket server({.log_level = WARN});
    espp::SocketReactor reactor({.log_level = WARN});
    std::atomic<int> received{0};
    std::atomic<bool> all_ok{true};
    auto id = reactor.add_udp_receiver(
        server,
        {.port = port,
         .buffer_size = kMaxDatagram,
         .on_receive_callback = [&](const ByteVector &data,
                                    const espp::Socket::Info &) -> std::optional<ByteVector> {
           const int seq = received.load();
           if (!matches(data.data(), data.size(), seq)) {
             all_ok = false;
           }
           ++received;
           return std::nullopt;
         }});
    check(id != espp::SocketReactor::INVALID_ID, "add_udp_receiver");
    espp::UdpSocket client({.log_level = WARN});
    auto send_and_wait = [&](int seq) {
      {
        alloc_count::Exempt sending;
        client.send(make_payload(seq), {.ip_address = kLoopback, .port = port});
      }
      return wait_until([&] { return received.load() == seq + 1; }, 2s);
    };
    bool delivered = true;
    alloc_count::exempt = true; // the test thread only generates traffic
    for (int seq = 0; seq < kWarmup; ++seq) {
      delivered = delivered && send_and_wait(seq);
    }
    std::size_t allocations = 0;
    {
      alloc_count::Window window;
      for (int seq = kWarmup; seq < kWarmup + kMeasured; ++seq) {
        delivered = delivered && send_and_wait(seq);
      }
      allocations = window.count();
    }
    alloc_count::exempt = false;
    check(delivered, "every datagram is dispatched");
    check(all_ok.load(), "every datagram arrives intact, at its own size");
    logger.info("  {} allocation(s) over {} datagrams", allocations, kMeasured);
    check(allocations == 0, "no allocation per datagram in the reactor path");
    reactor.stop();
  }

  // -------------------------------------------------------------------------
  // 3. UdpSocket's own receive task: no allocation per datagram
  // -------------------------------------------------------------------------
  logger.info("--- UdpSocket::start_receiving ---");
  {
    constexpr size_t port = 6313;
    espp::UdpSocket server({.log_level = WARN});
    std::atomic<int> received{0};
    std::atomic<bool> all_ok{true};
    espp::Task::BaseConfig task_config{.name = "udp_rx_test", .stack_size_bytes = 6 * 1024};
    check(server.start_receiving(
              task_config,
              {.port = port,
               .buffer_size = kMaxDatagram,
               .on_receive_callback = [&](const ByteVector &data,
                                          const espp::Socket::Info &) -> std::optional<ByteVector> {
                 if (!matches(data.data(), data.size(), received.load())) {
                   all_ok = false;
                 }
                 ++received;
                 return std::nullopt;
               }}),
          "start_receiving");
    espp::UdpSocket client({.log_level = WARN});
    auto send_and_wait = [&](int seq) {
      {
        alloc_count::Exempt sending;
        client.send(make_payload(seq), {.ip_address = kLoopback, .port = port});
      }
      return wait_until([&] { return received.load() == seq + 1; }, 2s);
    };
    bool delivered = true;
    alloc_count::exempt = true;
    for (int seq = 0; seq < kWarmup; ++seq) {
      delivered = delivered && send_and_wait(seq);
    }
    std::size_t allocations = 0;
    {
      alloc_count::Window window;
      for (int seq = kWarmup; seq < kWarmup + kMeasured; ++seq) {
        delivered = delivered && send_and_wait(seq);
      }
      allocations = window.count();
    }
    alloc_count::exempt = false;
    check(delivered, "every datagram is delivered");
    check(all_ok.load(), "every datagram arrives intact, at its own size");
    logger.info("  {} allocation(s) over {} datagrams", allocations, kMeasured);
    check(allocations == 0, "no allocation per datagram in the receive task");
    server.stop_receiving();
  }

  // -------------------------------------------------------------------------
  // 4. SocketReactor TCP stream: no allocation per readable event
  // -------------------------------------------------------------------------
  logger.info("--- SocketReactor TCP ---");
  {
    constexpr int port = 6314;
    constexpr size_t kChunk = 512;
    espp::TcpSocket listener({.log_level = WARN});
    check(listener.bind(port) && listener.listen(1), "listen on the loopback");
    espp::TcpSocket client({.log_level = WARN});
    std::unique_ptr<espp::TcpSocket> connection;
    std::thread acceptor([&] { connection = listener.accept(); });
    {
      alloc_count::Exempt connecting;
      check(client.connect({.ip_address = kLoopback, .port = static_cast<size_t>(port)}),
            "connect");
    }
    acceptor.join();
    check(connection != nullptr, "accept");
    if (connection) {
      espp::SocketReactor reactor({.log_level = WARN});
      std::atomic<size_t> bytes{0};
      std::atomic<bool> all_ok{true};
      auto id = reactor.add_tcp_stream(
          *connection,
          [&](espp::TcpSocket &, const ByteVector &data) {
            // the stream carries 0, 1, 2, ... (mod 251): check it in place
            size_t at = bytes.load();
            if (!std::all_of(data.begin(), data.end(),
                             [&at](uint8_t b) { return b == static_cast<uint8_t>(at++ % 251); })) {
              all_ok = false;
            }
            bytes += data.size();
          },
          kChunk);
      check(id != espp::SocketReactor::INVALID_ID, "add_tcp_stream");
      ByteVector chunk(kChunk);
      size_t sent = 0;
      auto send_and_wait = [&]() {
        {
          alloc_count::Exempt sending;
          std::generate(chunk.begin(), chunk.end(),
                        [&sent]() { return static_cast<uint8_t>(sent++ % 251); });
          client.transmit(chunk);
        }
        return wait_until([&] { return bytes.load() == sent; }, 2s);
      };
      bool delivered = true;
      alloc_count::exempt = true;
      for (int i = 0; i < kWarmup; ++i) {
        delivered = delivered && send_and_wait();
      }
      std::size_t allocations = 0;
      {
        alloc_count::Window window;
        for (int i = 0; i < kMeasured; ++i) {
          delivered = delivered && send_and_wait();
        }
        allocations = window.count();
      }
      alloc_count::exempt = false;
      check(delivered, "every chunk is delivered");
      check(all_ok.load(), "the stream arrives intact and in order");
      logger.info("  {} allocation(s) over {} chunks", allocations, kMeasured);
      check(allocations == 0, "no allocation per readable event in the reactor TCP path");
      reactor.stop();
    }
  }

  // -------------------------------------------------------------------------
  // 5. espp::Task's loop: no allocation per iteration, even for a callback too
  //    large for std::function's small buffer (the loop used to copy it every
  //    iteration; UdpSocket's receive task is one such callback)
  // -------------------------------------------------------------------------
  logger.info("--- Task loop ---");
  {
    std::atomic<int> iterations{0};
    std::array<uint8_t, 64> ballast{}; // captured by value: forces heap storage
    ballast[0] = 1;
    auto task = espp::Task::make_unique(
        {.callback =
             [&iterations, ballast](std::mutex &m, std::condition_variable &cv, bool &notified) {
               iterations += ballast[0];
               std::unique_lock<std::mutex> lock(m);
               cv.wait_for(lock, 1ms, [&notified] { return notified; });
               notified = false;
               return false;
             },
         .task_config = {.name = "alloc_test_task", .stack_size_bytes = 4096},
         .log_level = WARN});
    task->start();
    alloc_count::exempt = true;
    const bool warmed_up = wait_until([&] { return iterations.load() >= kWarmup; }, 2s);
    std::size_t allocations = 0;
    int looped = 0;
    {
      alloc_count::Window window;
      const int start = iterations.load();
      wait_until([&] { return iterations.load() >= start + kMeasured; }, 5s);
      looped = iterations.load() - start;
      allocations = window.count();
    }
    alloc_count::exempt = false;
    task->stop();
    check(warmed_up && looped >= kMeasured, "the task loops");
    logger.info("  {} allocation(s) over {} iterations", allocations, looped);
    check(allocations == 0, "no allocation per Task loop iteration");
  }

  logger.info("{} / {} checks passed", passed, total);
  return passed == total ? 0 : 1;
}
