// A peer that moves to another address keeping its GUID (issue #973), played
// by hand against a real participant over UDP - the QEMU interop harness
// points it at the device (run_qemu_interop.sh, ros_side_same_guid_move).
//
// A DHCP client given another lease may keep its participant and only
// replace its announcement (RTPS 2.5 8.5.3.1): same GUID prefix, its SPDP
// numbers going on, other unicast locators. Cyclone DDS and Fast DDS do not
// do it themselves, so this program plays that peer with hand-crafted
// datagrams (rtps_crafted.hpp):
//   1. at address A it announces itself (SPDP, every second) and a
//      best-effort reader on `topic` with no locator of its own (as Cyclone
//      DDS does: the writer sends to the participant's default locator). The
//      target's writer on that topic must start sending to A.
//   2. it moves to address B: the same participant announces B only (SPDP,
//      every second; nothing in SEDP). Everything the target sends to it must
//      go to B from then on - user DATA to B's default locator, discovery
//      traffic to B's metatraffic locator - and nothing to A any more.
// A and B use different ports as well as addresses, and each receive socket is
// bound to its own address and port: a datagram counts as "to B" only if it
// was sent to B's address (a target that changed the port but kept A's
// address would reach no socket), and A == B (both 127.0.0.1) still works for
// a local run against a host participant. Delivery is proven by user DATA
// (a DATA or DATA_FRAG submessage from a user-defined writer) at the default
// locator - a reliable writer's HEARTBEATs flow without any sample - while
// "nothing to A any more" counts every RTPS datagram. Our datagrams are sent
// from the address announced at the time.
//
// Usage: rtps_interop_mover <target_ip> <addr_a> <addr_b> [topic] [type] [phase_s]
//                           [target_meta_port] [target_spdp_port]
//   topic rt/qemu_tx, type std_msgs::msg::dds_::String_, phase_s 20,
//   target_meta_port 7410 (participant 0 of domain 0), target_spdp_port 7400
//
// Prints "MOVER ..." lines; exits 0 when every check passed.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "rtps_crafted.hpp"

using namespace std::chrono_literals;
using rtps_crafted::Bytes;

namespace {

const rtps::GuidPrefix_t kPrefix{{'M', 'O', 'V', 'E', 'R', 0, 0, 0, 0, 0x97, 0x30, 0x01}};
const rtps::EntityId_t kReader{{0, 0, 1}, rtps::EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY};
constexpr uint32_t kMetaA = 17410, kUserA = 17411; // at address A
constexpr uint32_t kMetaB = 17420, kUserB = 17421; // at address B

bool parse_ip(const char *text, rtps::Ip4AddressBytes &ip) {
  in_addr a{};
  if (inet_pton(AF_INET, text, &a) != 1) {
    return false;
  }
  std::memcpy(ip.data(), &a.s_addr, 4);
  return true;
}

sockaddr_in endpoint(const rtps::Ip4AddressBytes &ip, uint16_t port) {
  sockaddr_in sa{};
  sa.sin_family = AF_INET;
  sa.sin_port = htons(port);
  std::memcpy(&sa.sin_addr.s_addr, ip.data(), 4);
  return sa;
}

int bound_socket(const rtps::Ip4AddressBytes &ip, uint16_t port) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    return -1;
  }
  int one = 1;
  (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  const sockaddr_in sa = endpoint(ip, port);
  if (::bind(fd, reinterpret_cast<const sockaddr *>(&sa), sizeof(sa)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

// Datagrams from the target, per socket we listen on, and of those at the
// default (user) locators the ones carrying user DATA.
struct Counts {
  int meta_a = 0, user_a = 0, meta_b = 0, user_b = 0;
  int data_a = 0, data_b = 0;
};

// Whether an RTPS message carries a DATA or DATA_FRAG submessage from a
// user-defined writer (entity kind top bits 00; the builtin ones are 11).
bool has_user_data(const uint8_t *m, size_t n) {
  size_t p = 20; // the RTPS header
  while (p + 4 <= n) {
    const uint8_t id = m[p];
    const bool little = (m[p + 1] & 0x01) != 0;
    size_t len = little ? (m[p + 2] | (m[p + 3] << 8)) : ((m[p + 2] << 8) | m[p + 3]);
    if (len == 0 && id != static_cast<uint8_t>(rtps::SubmessageKind::PAD) &&
        id != static_cast<uint8_t>(rtps::SubmessageKind::INFO_TS)) {
      len = n - p - 4; // the last submessage runs to the end of the message
    }
    const bool data = id == static_cast<uint8_t>(rtps::SubmessageKind::DATA) ||
                      id == static_cast<uint8_t>(rtps::SubmessageKind::DATA_FRAG);
    // extraFlags (2), octetsToInlineQos (2), readerId (4), writerId (4): the
    // writer's entity kind is the last byte of writerId
    if (data && len >= 12 && p + 4 + 12 <= n && (m[p + 4 + 11] & 0xC0) == 0) {
      return true;
    }
    p += 4 + len;
  }
  return false;
}

struct Mover {
  rtps::Ip4AddressBytes target{}, a{}, b{};
  std::string topic = "rt/qemu_tx";
  std::string type = "std_msgs::msg::dds_::String_";
  uint16_t target_meta = 7410, target_spdp = 7400;
  std::array<int, 4> rx{-1, -1, -1, -1}; // meta A, user A, meta B, user B
  uint32_t spdp_sn = 0;

  void send(const rtps::Ip4AddressBytes &from, uint16_t to_port, const Bytes &m) const {
    const int fd = bound_socket(from, 0);
    if (fd < 0) {
      return;
    }
    const sockaddr_in to = endpoint(target, to_port);
    (void)::sendto(fd, m.data(), m.size(), 0, reinterpret_cast<const sockaddr *>(&to), sizeof(to));
    ::close(fd);
  }
  void announce(const rtps::Ip4AddressBytes &at, uint32_t meta, uint32_t user, bool with_reader) {
    send(at, target_spdp,
         rtps_crafted::message(kPrefix, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
                               rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, ++spdp_sn,
                               rtps_crafted::spdp(kPrefix, {at}, meta, user)));
    if (with_reader) { // the same change each time: the target keeps the first
      send(at, target_meta,
           rtps_crafted::message(
               kPrefix, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
               rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, 1,
               rtps_crafted::sedp(kPrefix, kReader, topic.c_str(), type.c_str(), nullptr, 0)));
    }
  }
  // Receive for `d`, counting the target's RTPS datagrams per port.
  void receive_for(std::chrono::milliseconds d, Counts &c) const {
    const auto end = std::chrono::steady_clock::now() + d;
    std::array<pollfd, 4> fds{};
    for (size_t i = 0; i < fds.size(); ++i) {
      fds[i] = {rx[i], POLLIN, 0};
    }
    std::array<uint8_t, 65536> buf{};
    while (true) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                            end - std::chrono::steady_clock::now())
                            .count();
      if (left <= 0 || ::poll(fds.data(), fds.size(), static_cast<int>(left)) <= 0) {
        return;
      }
      for (size_t i = 0; i < fds.size(); ++i) {
        if ((fds[i].revents & POLLIN) == 0) {
          continue;
        }
        sockaddr_in from{};
        socklen_t len = sizeof(from);
        const auto n =
            ::recvfrom(rx[i], buf.data(), buf.size(), 0, reinterpret_cast<sockaddr *>(&from), &len);
        if (n < 20 || std::memcmp(buf.data(), "RTPS", 4) != 0 ||
            std::memcmp(&from.sin_addr.s_addr, target.data(), 4) != 0) {
          continue;
        }
        int *counters[] = {&c.meta_a, &c.user_a, &c.meta_b, &c.user_b};
        ++*counters[i];
        if ((i == 1 || i == 3) && has_user_data(buf.data(), static_cast<size_t>(n))) {
          ++(i == 1 ? c.data_a : c.data_b);
        }
      }
    }
  }
  // One phase: announce at `at` every second for `seconds`, counting.
  Counts phase(const rtps::Ip4AddressBytes &at, uint32_t meta, uint32_t user, bool with_reader,
               int seconds, int grace_s) {
    Counts c;
    Counts ignored;
    for (int s = 0; s < seconds; ++s) {
      announce(at, meta, user, with_reader);
      receive_for(1s, s < grace_s ? ignored : c);
    }
    return c;
  }
};

void print(const char *what, const Counts &c) {
  std::printf("MOVER %s: from the target to A meta %d user %d (user DATA %d), to B meta %d user "
              "%d (user DATA %d)\n",
              what, c.meta_a, c.user_a, c.data_a, c.meta_b, c.user_b, c.data_b);
}

} // namespace

int main(int argc, char **argv) {
  Mover m;
  if (argc < 4 || !parse_ip(argv[1], m.target) || !parse_ip(argv[2], m.a) ||
      !parse_ip(argv[3], m.b)) {
    std::fprintf(stderr,
                 "usage: %s <target_ip> <addr_a> <addr_b> [topic] [type] [phase_s] "
                 "[target_meta_port] [target_spdp_port]\n",
                 argv[0]);
    return 2;
  }
  if (argc > 4) {
    m.topic = argv[4];
  }
  if (argc > 5) {
    m.type = argv[5];
  }
  const int phase_s = argc > 6 ? std::atoi(argv[6]) : 20;
  if (argc > 7) {
    m.target_meta = static_cast<uint16_t>(std::atoi(argv[7]));
  }
  if (argc > 8) {
    m.target_spdp = static_cast<uint16_t>(std::atoi(argv[8]));
  }
  // each bound to its own address: "to B" means to B's address, not any of ours
  m.rx = {bound_socket(m.a, kMetaA), bound_socket(m.a, kUserA), bound_socket(m.b, kMetaB),
          bound_socket(m.b, kUserB)};
  if (std::any_of(m.rx.begin(), m.rx.end(), [](int fd) { return fd < 0; })) {
    std::printf("MOVER cannot bind the receive ports %s:%u-%u / %s:%u-%u\n", argv[2], kMetaA,
                kUserA, argv[3], kMetaB, kUserB);
    return 2;
  }

  // 1. at A, with the reader: the target matches it and sends to A
  const Counts at_a = m.phase(m.a, kMetaA, kUserA, /*with_reader=*/true, phase_s, 0);
  print("at A", at_a);
  // 2. the same participant at B (SPDP only). The first 2 s are not counted:
  //    what the target had in flight to A then is not a failure.
  const Counts at_b = m.phase(m.b, kMetaB, kUserB, /*with_reader=*/false, phase_s, 2);
  print("moved to B", at_b);

  bool ok = true;
  const auto check = [&ok](bool cond, const char *what) {
    std::printf("MOVER %s: %s\n", cond ? "PASS" : "FAIL", what);
    ok = ok && cond;
  };
  check(at_a.data_a >= 5, "the target's writer sent user DATA to the reader at A");
  check(at_b.data_b >= 5,
        "after the move it sends user DATA to B (the default locator, address and port)");
  check(at_b.meta_b >= 1, "its discovery traffic goes to B's metatraffic locator");
  check(at_b.user_a == 0 && at_b.meta_a == 0, "nothing goes to A any more");
  for (const int fd : m.rx) {
    ::close(fd);
  }
  return ok ? 0 : 1;
}
