// A running Domain moves to another address and identity in place (issue #973).
//
// Two Domains in this process stand for two devices on a network, A and B,
// with traffic both ways: a reliable topic A -> B and a best-effort topic
// B -> A. A changes its address several times with
// Domain::changeLocalAddress(), alternating between this host's address and
// 127.0.0.1 (both reach this host: the sockets are bound to INADDR_ANY), and
// each time
//  - takes a new GUID prefix that differs only in the incarnation bytes
//    (10-11), the same Writer / Reader objects carrying on;
//  - is no longer known to B by its old prefix within a second (A disposed
//    its old identity) and is known by the new one, at the new address;
//  - B holds none of A's earlier identities, A still holds B, and each
//    endpoint holds one proxy afterwards: nothing leaks across the changes
//    (other participants on the network, a ROS 2 node on the developer's
//    LAN, are not counted);
//  - traffic resumes both ways within a few seconds (the gap is printed);
//  - B never receives a sample twice: A's writers dropped their histories
//    (VOLATILE: what was written for the old identity is not sent again).
// Then two moves back to back: B drops both old identities, not by lease.
// Also: refused from inside a receive callback, and before completeInit().
//
// Exits 0 on success, 1 on the first failed check.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "rtps/entities/Domain.hpp"

#include "rtps_common.hpp"

using namespace std::chrono_literals;

namespace {

#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                                          \
      return false;                                                                                \
    }                                                                                              \
  } while (0)

constexpr const char *kTopicAB = "readdress_ab";
constexpr const char *kTopicBA = "readdress_ba";
constexpr const char *kType = "ReaddressType";
constexpr int kRounds = 6;
constexpr auto kResumeDeadline = 10s;

// The newest counter value received on each topic, and how many samples
// arrived numbered at or below one already received.
struct Received {
  std::atomic<uint32_t> newest{0};
  std::atomic<uint32_t> count{0};
  std::atomic<uint32_t> repeats{0};
};
Received g_ab; // at B, from A (reliable)
Received g_ba; // at A, from B (best effort)

void on_sample(void *arg, const rtps::ReaderCacheChange &change) {
  auto *received = static_cast<Received *>(arg);
  uint8_t buf[8] = {0};
  if (!change.copyInto(buf, sizeof(buf))) {
    return;
  }
  const uint32_t value = static_cast<uint32_t>(buf[4]) | (static_cast<uint32_t>(buf[5]) << 8) |
                         (static_cast<uint32_t>(buf[6]) << 16) |
                         (static_cast<uint32_t>(buf[7]) << 24); // little-endian, as published
  if (value <= received->newest.load()) {
    ++received->repeats;
  } else {
    received->newest = value;
  }
  ++received->count;
}

bool publish(rtps::Writer *writer, uint32_t value) {
  // CDR_LE + a little-endian uint32, whatever the host's byte order
  const uint8_t payload[8] = {0x00,
                              0x01,
                              0x00,
                              0x00,
                              static_cast<uint8_t>(value),
                              static_cast<uint8_t>(value >> 8),
                              static_cast<uint8_t>(value >> 16),
                              static_cast<uint8_t>(value >> 24)};
  return writer->newChange(rtps::ChangeKind_t::ALIVE, payload, sizeof(payload)) != nullptr;
}

rtps::Domain *g_domain_a = nullptr;
std::atomic<int> g_refused_in_callback{-1}; // -1 not tried, 1 refused, 0 accepted

void on_sample_try_change(void *arg, const rtps::ReaderCacheChange &change) {
  if (g_refused_in_callback.load() == -1 && g_domain_a != nullptr) {
    // From a receive callback: must be refused (it would wait for itself).
    g_refused_in_callback = g_domain_a->changeLocalAddress(g_domain_a->localAddress(), 24) ? 0 : 1;
  }
  on_sample(arg, change);
}

bool parse_ip(const std::string &text, rtps::Ip4AddressBytes &ip) {
  unsigned a = 0, b = 0, c = 0, d = 0;
  char trailing = 0;
  if (std::sscanf(text.c_str(), "%u.%u.%u.%u%c", &a, &b, &c, &d, &trailing) != 4 || a > 255 ||
      b > 255 || c > 255 || d > 255) {
    return false;
  }
  ip = {static_cast<uint8_t>(a), static_cast<uint8_t>(b), static_cast<uint8_t>(c),
        static_cast<uint8_t>(d)};
  return true;
}

bool run_checks() {
  rtps::Ip4AddressBytes host{};
  CHECK(parse_ip(rtps_test::guess_local_ipv4(), host), "parse the local address");
  const rtps::Ip4AddressBytes loopback{127, 0, 0, 1};
  // Alternate between the host's address and loopback (the same one twice on
  // a host whose only address is loopback: a new identity all the same).
  const rtps::Ip4AddressBytes other = host[0] == 127 ? host : loopback;
  std::printf("host address %d.%d.%d.%d\n", host[0], host[1], host[2], host[3]);

  {
    rtps::Domain idle(host);
    CHECK(!idle.changeLocalAddress(loopback, 8), "refused before completeInit()");
  }

  static rtps::Domain domain_a(host);
  static rtps::Domain domain_b(host);
  g_domain_a = &domain_a;
  rtps::Participant *a = domain_a.createParticipant();
  rtps::Participant *b = domain_b.createParticipant();
  CHECK(a != nullptr && b != nullptr, "participants created");
  CHECK(domain_a.completeInit() && domain_b.completeInit(), "completeInit");

  rtps::Writer *a_out = domain_a.createWriter(*a, kTopicAB, kType, /*reliable=*/true);
  rtps::Reader *a_in = domain_a.createReader(*a, kTopicBA, kType, /*reliable=*/false);
  rtps::Writer *b_out = domain_b.createWriter(*b, kTopicBA, kType, /*reliable=*/false);
  rtps::Reader *b_in = domain_b.createReader(*b, kTopicAB, kType, /*reliable=*/true);
  CHECK(a_out && a_in && b_out && b_in, "endpoints created");
  CHECK(b_in->registerCallback(on_sample, &g_ab) != 0, "callback at B");
  CHECK(a_in->registerCallback(on_sample_try_change, &g_ba) != 0, "callback at A");

  uint32_t next_ab = 0;
  uint32_t next_ba = 0;
  // Publish both ways until each side received more than it had at `since`.
  auto flow = [&](uint32_t since_ab, uint32_t since_ba, std::chrono::milliseconds &gap) {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < kResumeDeadline) {
      publish(a_out, ++next_ab);
      publish(b_out, ++next_ba);
      std::this_thread::sleep_for(20ms);
      if (g_ab.count.load() > since_ab && g_ba.count.load() > since_ba) {
        gap = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start);
        return true;
      }
    }
    return false;
  };

  std::chrono::milliseconds gap{};
  CHECK(flow(0, 0, gap), "traffic flows both ways before any change");
  std::printf("discovered and flowing after %lld ms\n", static_cast<long long>(gap.count()));
  CHECK(g_refused_in_callback.load() == 1, "changeLocalAddress() refused in a receive callback");

  std::vector<rtps::GuidPrefix_t> earlier; // A's identities before this one
  for (int round = 1; round <= kRounds; ++round) {
    const rtps::Ip4AddressBytes to = (round % 2 == 1) ? other : host;
    const rtps::GuidPrefix_t old = a->m_guidPrefix;
    const uint32_t before_ab = g_ab.count.load();
    const uint32_t before_ba = g_ba.count.load();
    CHECK(domain_a.changeLocalAddress(to, to[0] == 127 ? 8 : 24), "changeLocalAddress");
    const rtps::GuidPrefix_t now = a->m_guidPrefix;
    CHECK(!(now == old), "a new GUID prefix");
    CHECK(std::memcmp(now.id.data(), old.id.data(), 10) == 0, "only the incarnation bytes changed");
    CHECK(domain_a.localAddress() == to, "the new address is the Domain's");

    // The old identity is disposed (not left to its lease, which is longer).
    const auto changed = std::chrono::steady_clock::now();
    while (b->findRemoteParticipant(old) != nullptr &&
           std::chrono::steady_clock::now() - changed < 3s) {
      std::this_thread::sleep_for(10ms);
    }
    const auto dropped = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - changed);
    CHECK(b->findRemoteParticipant(old) == nullptr, "B dropped A's old identity");

    CHECK(flow(before_ab, before_ba, gap), "traffic resumes both ways");
    rtps::ParticipantProxyData seen;
    CHECK(b->copyRemoteParticipant(now, seen), "B knows A's new identity");
    bool at_new_address = false;
    for (const auto &l : seen.m_metatrafficUnicastLocatorList) {
      at_new_address = at_new_address || (l.isValid() && l.address == to);
    }
    CHECK(at_new_address, "B holds A at its new address");
    earlier.push_back(old);
    for (const auto &e : earlier) {
      CHECK(b->findRemoteParticipant(e) == nullptr, "B holds none of A's earlier identities");
    }
    CHECK(a->findRemoteParticipant(b->m_guidPrefix) != nullptr, "A holds B again");
    CHECK(a_out->getProxiesCount() == 1 && a_in->getProxiesCount() == 1,
          "A's endpoints hold one proxy each");
    CHECK(b_out->getProxiesCount() == 1 && b_in->getProxiesCount() == 1,
          "B's endpoints hold one proxy each");
    std::printf("round %d: -> %d.%d.%d.%d, incarnation %02x%02x, old one dropped by B after %lld "
                "ms, traffic both ways after %lld ms\n",
                round, to[0], to[1], to[2], to[3], now.id[10], now.id[11],
                static_cast<long long>(dropped.count()), static_cast<long long>(gap.count()));
  }
  // Two moves back to back, before A's protocol loop announces: the first
  // identity's dispose must not be lost to the second move (B would keep it
  // until its lease ran out).
  {
    const rtps::GuidPrefix_t first = a->m_guidPrefix;
    const rtps::Ip4AddressBytes here = domain_a.localAddress();
    const rtps::Ip4AddressBytes there = here == host ? other : host;
    const uint32_t before_ab = g_ab.count.load();
    const uint32_t before_ba = g_ba.count.load();
    CHECK(domain_a.changeLocalAddress(there, there[0] == 127 ? 8 : 24), "first of two moves");
    const rtps::GuidPrefix_t middle = a->m_guidPrefix;
    CHECK(domain_a.changeLocalAddress(here, here[0] == 127 ? 8 : 24), "second of two moves");
    const auto changed = std::chrono::steady_clock::now();
    while ((b->findRemoteParticipant(first) != nullptr ||
            b->findRemoteParticipant(middle) != nullptr) &&
           std::chrono::steady_clock::now() - changed < 3s) {
      std::this_thread::sleep_for(10ms);
    }
    CHECK(b->findRemoteParticipant(first) == nullptr,
          "B dropped the identity before two back-to-back moves");
    CHECK(b->findRemoteParticipant(middle) == nullptr,
          "B dropped the identity between two back-to-back moves");
    CHECK(flow(before_ab, before_ba, gap), "traffic resumes both ways after two moves");
    CHECK(b->findRemoteParticipant(a->m_guidPrefix) != nullptr, "B knows A's latest identity");
    std::printf("two moves back to back: both old identities dropped by B, traffic both ways "
                "after %lld ms\n",
                static_cast<long long>(gap.count()));
  }
  CHECK(g_ab.repeats.load() == 0, "B never received a sample of A twice (histories dropped)");
  std::printf("A -> B: %u samples, B -> A: %u samples, repeats %u / %u\n", g_ab.count.load(),
              g_ba.count.load(), g_ab.repeats.load(), g_ba.repeats.load());

  domain_a.stop();
  domain_b.stop();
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
