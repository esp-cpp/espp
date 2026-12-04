// RtpsParticipant::set_interface_address() on a running participant (issue #973).
//
// Two participants in this process: a server (a topic it publishes, an echo
// service, a service that never answers) and a client (a reader, a client of
// each service, a native client of a service nobody serves). The client moves
// to another address - 127.0.0.1 and back, both reach this host - and each
// time:
//  - its calls in flight are given up at once (on_abandon runs before
//    set_interface_address() returns, pending_count() is 0), ROS-style and
//    native alike: their replies would be addressed to the old identity;
//  - the echo service answers a new call, correlated with the new identity;
//  - the server's samples reach it again.
// Also: refused when not started, and for an invalid address.
//
// Exits 0 on success, 1 on the first failed check.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "rtps_common.hpp"
#include "rtps_participant.hpp"

using namespace std::chrono_literals;
using Rtps = espp::RtpsParticipant;

namespace {

#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                                          \
      return false;                                                                                \
    }                                                                                              \
  } while (0)

const std::vector<uint8_t> kRequest{0x00, 0x01, 0x00, 0x00, 1, 0, 0, 0, 0, 0,
                                    0,    0,    2,    0,    0, 0, 0, 0, 0, 0};
constexpr const char *kSrvType = "example_interfaces::srv::dds_::AddTwoInts";
constexpr const char *kTopic = "rt/readdress";
constexpr const char *kMsgType = "std_msgs::msg::dds_::UInt32_";

bool run_checks() {
  {
    Rtps idle({.log_level = espp::Logger::Verbosity::NONE});
    CHECK(!idle.set_interface_address("127.0.0.1"), "refused when not started");
  }

  Rtps server({.log_level = espp::Logger::Verbosity::ERROR});
  Rtps client({.log_level = espp::Logger::Verbosity::ERROR});
  CHECK(server.start() && client.start(), "start");
  CHECK(!client.set_interface_address("not.an.address"), "an invalid address is refused");
  const std::string host = rtps_test::guess_local_ipv4();
  const std::string other = host.rfind("127.", 0) == 0 ? host : "127.0.0.1";

  CHECK(server.add_writer({.topic = kTopic, .type_name = kMsgType}), "server writer");
  std::atomic<uint32_t> samples{0};
  CHECK(client.add_reader({.topic = kTopic,
                           .type_name = kMsgType,
                           .on_sample = [&samples](std::span<const uint8_t>) { ++samples; }}),
        "client reader");
  CHECK(server.add_service_server({.service = "/readdress_echo", .type_name = kSrvType},
                                  [](std::span<const uint8_t> request) {
                                    return std::vector<uint8_t>(request.begin(), request.end());
                                  }),
        "echo server");
  std::vector<Rtps::ServiceResponder> held; // never answered
  std::mutex held_mutex;
  CHECK(server.add_service_server_deferred(
            {.service = "/readdress_hold", .type_name = kSrvType},
            [&](std::span<const uint8_t>, Rtps::ServiceResponder responder) {
              std::lock_guard<std::mutex> lock(held_mutex);
              held.push_back(std::move(responder));
            }),
        "holding server");
  auto echo = client.add_service_client(
      {.service = "/readdress_echo", .type_name = kSrvType, .request_timeout = 30s});
  auto hold = client.add_service_client(
      {.service = "/readdress_hold", .type_name = kSrvType, .request_timeout = 30s});
  auto native = client.add_native_service_client({.service = "/readdress_nobody",
                                                  .type_name = "espp::native::Nobody",
                                                  .request_timeout = 30s});
  CHECK(echo && hold && native, "clients");

  auto publish_until = [&](uint32_t since, std::chrono::milliseconds &took) {
    const auto start = std::chrono::steady_clock::now();
    const std::vector<uint8_t> sample{0x00, 0x01, 0x00, 0x00, 7, 0, 0, 0};
    while (std::chrono::steady_clock::now() - start < 10s) {
      (void)server.publish(kTopic, sample);
      std::this_thread::sleep_for(20ms);
      if (samples.load() > since) {
        took = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start);
        return true;
      }
    }
    return false;
  };

  std::chrono::milliseconds took{};
  CHECK(echo->wait_for_server(10s) && hold->wait_for_server(10s), "servers matched");
  CHECK(publish_until(0, took), "samples flow before any change");

  for (int round = 1; round <= 4; ++round) {
    const std::string to = (round % 2 == 1) ? other : host;
    std::atomic<int> abandoned{0};
    CHECK(hold->wait_for_server(10s), "the holding server is matched");
    CHECK(hold->call_async(
              kRequest, [](std::span<const uint8_t>) {}, [&abandoned]() { ++abandoned; }),
          "a call to the holding server is in flight");
    CHECK(native->call_async(
              kRequest, [](std::span<const uint8_t>) {}, [&abandoned]() { ++abandoned; }),
          "a native call is in flight");
    CHECK(hold->pending_count() == 1 && native->pending_count() == 1, "both pending");

    const uint32_t before = samples.load();
    CHECK(client.set_interface_address(to), "set_interface_address");
    CHECK(abandoned.load() == 2, "the calls in flight were given up at once");
    CHECK(hold->pending_count() == 0 && native->pending_count() == 0, "nothing pending");

    const auto moved = std::chrono::steady_clock::now();
    CHECK(echo->wait_for_server(10s), "the echo server is matched again");
    const auto reply = echo->call(kRequest, 5s);
    CHECK(reply.has_value() && *reply == kRequest, "a new call is answered");
    const auto answered = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - moved);
    CHECK(publish_until(before, took), "samples reach it again");
    std::printf("round %d: -> %s, echo answered after %lld ms, samples again after %lld ms\n",
                round, to.c_str(), static_cast<long long>(answered.count()),
                static_cast<long long>(took.count()));
  }

  client.stop();
  server.stop();
  return true;
}

} // namespace

int main() {
  if (!run_checks()) {
    return 1;
  }
  std::printf("PASS\n");
  return 0;
}
