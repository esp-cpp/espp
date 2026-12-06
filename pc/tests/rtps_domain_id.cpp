// Per-participant DDS domain id (RtpsParticipant::Config::domain_id).
//
// Two domains in one process, each with a writer and a reader on the SAME
// topic and type: every reader must get its own domain's samples and none of
// the other domain's. Before the domain id was a runtime setting, every
// participant in a build shared Config::DOMAIN_ID, so these four would have
// been one domain and each reader would have seen both writers.
//
// Also checks the edges:
// - an unset domain_id runs on the build's default;
// - start() refuses an id above max_domain_id() (its ports would leave the UDP
//   port range), and so does the engine: such a Domain creates no participant
//   (no unicast ports bound on a wrapped port block);
// - on the last domain, 232, whose block ends at port 65535, dedicated endpoint
//   ports never wrap below the domain's own block, however many come and go.
//
// Exits 0 when all of these hold and both readers got kRequired samples of
// their own domain and none of the other's within the deadline.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "cdr.hpp"
#include "rtps/config.hpp"
#include "rtps/entities/Domain.hpp"
#include "rtps/utils/udpUtils.hpp"
#include "rtps_participant.hpp"

#include "rtps_common.hpp"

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

  // 2. An id above max_domain_id() is refused, by the facade and by the engine.
  if (Rtps::max_domain_id() != rtps::MAX_DOMAIN_ID) {
    std::printf("FAIL: max_domain_id() is %u, the engine's limit %u\n",
                static_cast<unsigned>(Rtps::max_domain_id()),
                static_cast<unsigned>(rtps::MAX_DOMAIN_ID));
    return 1;
  }
  // Refused as given, not narrowed first: 300 would otherwise run as 44, and 256
  // on the robots' domain 0.
  for (const int bad : {Rtps::max_domain_id() + 1, 256, 300, -1}) {
    Rtps too_high({.domain_id = bad});
    if (too_high.domain_id() != bad) {
      std::printf("FAIL: domain_id() reports %d for a configured %d\n", too_high.domain_id(), bad);
      return 1;
    }
    if (too_high.start()) {
      std::printf("FAIL: start() accepted domain id %d\n", bad);
      too_high.stop();
      return 1;
    }
  }
  // Participant ids whose unicast ports would leave the domain's block, or pass
  // 65535 on the last domain (and wrap onto ports 0, 1, ...), are never probed.
  if (!rtps::participantPortsFit(rtps::MAX_DOMAIN_ID, 62) ||
      rtps::participantPortsFit(rtps::MAX_DOMAIN_ID, 63) || !rtps::participantPortsFit(0, 119) ||
      rtps::participantPortsFit(0, 120)) {
    std::printf("FAIL: participantPortsFit: domain 232 must fit ids up to 62 (port 65535), any "
                "domain ids up to 119 (offset 249)\n");
    return 1;
  }
  // The engine checks below only bind ports; any local address will do.
  rtps::Ip4AddressBytes ip_bytes{127, 0, 0, 1};
  {
    unsigned a = 0, b = 0, c = 0, d = 0;
    if (std::sscanf(rtps_test::guess_local_ipv4().c_str(), "%u.%u.%u.%u", &a, &b, &c, &d) == 4) {
      ip_bytes = {static_cast<uint8_t>(a), static_cast<uint8_t>(b), static_cast<uint8_t>(c),
                  static_cast<uint8_t>(d)};
    }
  }
  {
    // 255: its block would start at 7400 + 250 * 255, which wraps to 5614.
    rtps::Domain engine_too_high(ip_bytes, {.domain_id = 255});
    if (engine_too_high.createParticipant() != nullptr) {
      std::printf("FAIL: the engine created a participant on domain 255\n");
      return 1;
    }
  }

  // 3. Domain 232's dedicated endpoint ports stay inside its block. The block
  // starts at 65400; dedicated ports start at offset 100, so only 65500..65535
  // exist. Creating and deleting banded readers walks the allocator through
  // them and past their end, which must fall back to the shared port rather
  // than wrap to 0 and then to ports 1..113.
  {
    constexpr int kChurn = 60;
    const rtps::Ip4Port_t first_dedicated = rtps::getDomainPortBase(rtps::MAX_DOMAIN_ID) + 100;
    rtps::Domain last(ip_bytes, {.domain_id = rtps::MAX_DOMAIN_ID});
    rtps::Participant *part = last.createParticipant();
    if (part == nullptr || !last.completeInit()) {
      std::printf("FAIL: no participant on domain %u\n",
                  static_cast<unsigned>(rtps::MAX_DOMAIN_ID));
      return 1;
    }
    int dedicated = 0;
    for (int i = 0; i < kChurn; ++i) {
      rtps::Reader *reader = last.createReader(*part, "domain_232_churn", "Churn", true,
                                               {0, 0, 0, 0}, {.band = espp::QosBand::High});
      if (reader == nullptr) {
        std::printf("FAIL: createReader %d on domain %u\n", i,
                    static_cast<unsigned>(rtps::MAX_DOMAIN_ID));
        return 1;
      }
      if (reader->m_attributes.hasDedicatedPort) {
        const auto port = reader->m_attributes.unicastLocator.port;
        if (port < first_dedicated) {
          std::printf("FAIL: dedicated port %u on domain %u is below its block (%u..65535)\n",
                      static_cast<unsigned>(port), static_cast<unsigned>(rtps::MAX_DOMAIN_ID),
                      static_cast<unsigned>(first_dedicated));
          return 1;
        }
        ++dedicated;
      }
      if (!last.deleteReader(*part, reader)) {
        std::printf("FAIL: deleteReader %d\n", i);
        return 1;
      }
      // Let the released socket close: retired sockets count against the
      // dedicated-port ration until their fd is gone.
      std::this_thread::sleep_for(10ms);
    }
    std::printf("domain %u: %d of %d banded readers got a dedicated port\n",
                static_cast<unsigned>(rtps::MAX_DOMAIN_ID), dedicated, kChurn);
    if (dedicated == 0 || dedicated > 65535 - first_dedicated + 1) {
      std::printf("FAIL: %d dedicated ports on domain %u (expected 1..%u)\n", dedicated,
                  static_cast<unsigned>(rtps::MAX_DOMAIN_ID),
                  static_cast<unsigned>(65535 - first_dedicated + 1));
      return 1;
    }
  }

  // 4. Two domains, same topic: no cross-talk.
  Rtps pub_a({.domain_id = kDomainA});
  Rtps sub_a({.domain_id = kDomainA});
  Rtps pub_b({.domain_id = kDomainB});
  Rtps sub_b({.domain_id = kDomainB});
  if (pub_a.domain_id() != int{kDomainA} || sub_b.domain_id() != int{kDomainB}) {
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
