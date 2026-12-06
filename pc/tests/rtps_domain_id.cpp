// Per-participant DDS domain id (RtpsParticipant::Config::domain_id).
//
// Two domains in one process, each with a writer and a reader on the SAME
// topic and type: every reader must get its own domain's samples and none of
// the other domain's. Before the domain id was a runtime setting, every
// participant in a build shared Config::DOMAIN_ID, so these four would have
// been one domain and each reader would have seen both writers.
//
// Also checks the edges: an unset domain_id runs on the build's default, and
// start() refuses an id above kMaxDomainId (its ports would leave the UDP port
// range).
//
// Exits 0 when both readers got kRequired samples of their own domain and none
// of the other's within the deadline.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "cdr.hpp"
#include "rtps/config.hpp"
#include "rtps_participant.hpp"

struct StringMsg {
  std::string data;
};

inline std::span<const uint8_t> u8_span(const std::vector<std::byte> &bytes) {
  return {reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size()};
}

using namespace std::chrono_literals;
using Rtps = espp::RtpsParticipant;

namespace {

// Domain ids away from 0, so a ROS 2 graph or another espp process on the
// default domain cannot add samples to the counts.
constexpr uint8_t kDomainA = 42;
constexpr uint8_t kDomainB = 43;

struct Counts {
  std::atomic<int> own{0};
  std::atomic<int> foreign{0};
};

// A reader that sorts every sample by the domain tag its payload starts with.
bool add_counting_reader(Rtps &participant, const char *topic, const char *type, char own_tag,
                         Counts &counts) {
  return participant.add_reader({.topic = topic,
                                 .type_name = type,
                                 .reliability = Rtps::Reliability::RELIABLE,
                                 .on_sample = [&counts, own_tag](std::span<const uint8_t> payload) {
                                   auto msg = cdr::deserialize<StringMsg>(std::as_bytes(payload));
                                   if (!msg || msg->data.empty()) {
                                     return;
                                   }
                                   if (msg->data.front() == own_tag) {
                                     counts.own.fetch_add(1);
                                   } else {
                                     counts.foreign.fetch_add(1);
                                   }
                                 }});
}

} // namespace

int main() {
  constexpr int kRequired = 5;
  constexpr auto kDeadline = 20s;
  const char *topic = "domain_isolation";
  const char *type = "std_msgs::msg::dds_::String_";

  // 1. An unset domain id is the build's default.
  {
    Rtps unset({});
    if (unset.domain_id() != rtps::Config::DOMAIN_ID ||
        Rtps::default_domain_id() != rtps::Config::DOMAIN_ID) {
      std::printf("FAIL: unset domain_id is %u, default %u, build default %u\n",
                  static_cast<unsigned>(unset.domain_id()),
                  static_cast<unsigned>(Rtps::default_domain_id()),
                  static_cast<unsigned>(rtps::Config::DOMAIN_ID));
      return 1;
    }
  }

  // 2. An id above kMaxDomainId is refused.
  {
    Rtps too_high({.domain_id = static_cast<uint8_t>(Rtps::kMaxDomainId + 1)});
    if (too_high.start()) {
      std::printf("FAIL: start() accepted domain id %u\n",
                  static_cast<unsigned>(Rtps::kMaxDomainId + 1));
      too_high.stop();
      return 1;
    }
  }

  // 3. Two domains, same topic: no cross-talk.
  Rtps pub_a({.domain_id = kDomainA});
  Rtps sub_a({.domain_id = kDomainA});
  Rtps pub_b({.domain_id = kDomainB});
  Rtps sub_b({.domain_id = kDomainB});
  if (pub_a.domain_id() != kDomainA || sub_b.domain_id() != kDomainB) {
    std::printf("FAIL: domain_id() does not report the configured id\n");
    return 1;
  }
  if (!pub_a.start() || !sub_a.start() || !pub_b.start() || !sub_b.start()) {
    std::printf("FAIL: start\n");
    return 1;
  }
  const Rtps::WriterConfig writer{
      .topic = topic, .type_name = type, .reliability = Rtps::Reliability::RELIABLE};
  if (!pub_a.add_writer(writer) || !pub_b.add_writer(writer)) {
    std::printf("FAIL: add_writer\n");
    return 1;
  }
  Counts got_a;
  Counts got_b;
  if (!add_counting_reader(sub_a, topic, type, 'A', got_a) ||
      !add_counting_reader(sub_b, topic, type, 'B', got_b)) {
    std::printf("FAIL: add_reader\n");
    return 1;
  }

  int sent = 0;
  const auto start = std::chrono::steady_clock::now();
  while ((got_a.own.load() < kRequired || got_b.own.load() < kRequired) &&
         std::chrono::steady_clock::now() - start < kDeadline) {
    auto a = cdr::serialize<cdr::xcdr1>(StringMsg{"A " + std::to_string(sent)});
    auto b = cdr::serialize<cdr::xcdr1>(StringMsg{"B " + std::to_string(sent)});
    if (a && b && pub_a.publish(topic, u8_span(*a)) && pub_b.publish(topic, u8_span(*b))) {
      sent++;
    }
    std::this_thread::sleep_for(100ms);
  }
  // Give a stray cross-domain sample time to arrive before counting.
  std::this_thread::sleep_for(500ms);

  std::printf("sent=%d domain %u: own=%d foreign=%d, domain %u: own=%d foreign=%d\n", sent,
              static_cast<unsigned>(kDomainA), got_a.own.load(), got_a.foreign.load(),
              static_cast<unsigned>(kDomainB), got_b.own.load(), got_b.foreign.load());
  pub_a.stop();
  sub_a.stop();
  pub_b.stop();
  sub_b.stop();

  const bool delivered = got_a.own.load() >= kRequired && got_b.own.load() >= kRequired;
  const bool isolated = got_a.foreign.load() == 0 && got_b.foreign.load() == 0;
  if (delivered && isolated) {
    std::printf("PASS\n");
    return 0;
  }
  std::printf("FAIL: %s\n", !delivered ? "a domain did not deliver its own samples"
                                       : "a reader got the other domain's samples");
  return 1;
}
