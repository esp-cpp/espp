// A known peer that announces other unicast locators is followed (issue #973).
//
// A DHCP client given another address keeps its participant and replaces its
// announcement in place (RTPS 2.5 8.5.3.1): same GUID prefix, its SPDP
// numbers going on, other unicast locators. Its announcements used to only
// refresh its lease, so everything we held for it - the participant's
// locators, the proxies of its builtin endpoints at ours, the proxies of its
// user endpoints at our user endpoints, the SEDP registry's records - kept
// the address it had left, and nothing went to it again until it was rebuilt.
//
// Hand-crafted datagrams fed to a real participant with newMessage(), as
// rtps_participant_restart.cpp does (the scenario follows the reproducer in
// the issue). A peer is discovered at 127.0.0.9 with
//   - a user reader that announces its own unicast locator (as Fast DDS and
//     this engine do), matched to our writer,
//   - a user writer that announces none (as Cyclone DDS does: its traffic
//     goes to the participant's default locator), matched to our reader,
//   - a user writer on a topic we have no reader for yet (it stays in the
//     SEDP registry), with a port of its own.
// Then:
//  1. It announces 127.0.0.33 in SPDP only. Everything follows - without
//     unmatching anything (each endpoint keeps exactly its one proxy) - and a
//     reader created afterwards matches the registry's record at the new
//     address, the record keeping its own port.
//  2. A stale announcement (numbered below the newest, from before the move)
//     and a duplicate do not move it back.
//  3. Its reader is re-announced in SEDP with another port: that proxy and
//     its record take it.
//  4. It moves to two networks, listing an off-subnet locator first: its
//     builtin proxies take the one on our subnet, as on discovery.
//  5. It lists the same locators in another order: nothing moves.
//  6. It keeps its address and announces another default port: the proxy of
//     the endpoint that uses the participant's default follows it, port
//     included; an endpoint's own port is kept.
//  7. Another participant re-announces the peer's reader at an address of
//     its own: ignored (a participant announces only its own endpoints).
//
// Exits 0 on success, 1 on the first failed check.

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "rtps/entities/Domain.hpp"
#include "rtps/entities/Reader.hpp"
#include "rtps/entities/Writer.hpp"
#include "rtps/messages/MessageTypes.hpp"

namespace {

using Bytes = std::vector<uint8_t>;
using rtps::SMElement::ParameterId;

#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                                          \
      return false;                                                                                \
    }                                                                                              \
  } while (0)

const std::array<uint8_t, 2> kVendor = rtps::Config::VENDOR_ID.vendorId;
const rtps::GuidPrefix_t kPeer{
    {0x24, 0x6f, 0x28, 0xaa, 0xbb, 1, 0, kVendor[0], kVendor[1], 0, 0x11, 0x22}};
const rtps::EntityId_t kPeerReader{{0, 0, 2}, rtps::EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY};
const rtps::EntityId_t kPeerWriter{{0, 0, 3}, rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY};
const rtps::EntityId_t kPeerLateWriter{{0, 0, 4},
                                       rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY};
constexpr const char *kOutTopic = "locator_change_out"; // our writer -> the peer's reader
constexpr const char *kInTopic = "locator_change_in";   // the peer's writer -> our reader
constexpr const char *kLateTopic = "locator_change_late";
constexpr const char *kType = "LocatorChangeType";
constexpr uint32_t kMetaPort = 7410;
constexpr uint32_t kUserPort = 7411;
constexpr uint32_t kLatePort = 7415; // the late writer's own port

void u16(Bytes &p, uint16_t v) {
  p.push_back(v & 0xFF);
  p.push_back(v >> 8);
}
void u32(Bytes &p, uint32_t v) {
  for (int i = 0; i < 4; ++i) {
    p.push_back((v >> (8 * i)) & 0xFF);
  }
}
void entity(Bytes &p, const rtps::EntityId_t &id) {
  p.insert(p.end(), id.entityKey.begin(), id.entityKey.end());
  p.push_back(static_cast<uint8_t>(id.entityKind));
}
void param(Bytes &p, ParameterId pid, const Bytes &value) {
  u16(p, static_cast<uint16_t>(pid));
  u16(p, static_cast<uint16_t>(value.size()));
  p.insert(p.end(), value.begin(), value.end());
}
// The participant feed() sends as, and whose GUID spdp() announces: the peer,
// but for step 7.
rtps::GuidPrefix_t g_sender = kPeer;
Bytes guid_of(const rtps::GuidPrefix_t &prefix, const rtps::EntityId_t &id) {
  Bytes v(prefix.id.begin(), prefix.id.end());
  entity(v, id);
  return v;
}
Bytes guid(const rtps::EntityId_t &id) { return guid_of(kPeer, id); } // one of the peer's
Bytes locator(const rtps::Ip4AddressBytes &ip, uint32_t port) {
  Bytes v;
  u32(v, static_cast<uint32_t>(rtps::LocatorKind_t::LOCATOR_KIND_UDPv4));
  u32(v, port);
  v.insert(v.end(), 12, 0);
  v.insert(v.end(), ip.begin(), ip.end());
  return v;
}
Bytes string(const char *s) {
  Bytes v;
  u32(v, static_cast<uint32_t>(std::strlen(s) + 1));
  v.insert(v.end(), s, s + std::strlen(s) + 1);
  v.resize((v.size() + 3) & ~size_t{3});
  return v;
}
rtps::Ip4AddressBytes loopback(uint8_t host) { return {127, 0, 0, host}; }

// The peer's participant announcement, with its unicast locators (metatraffic
// and default) on each of `ips`, in that order.
Bytes spdp(const std::vector<rtps::Ip4AddressBytes> &ips, uint32_t default_port = kUserPort) {
  Bytes p{0x00, 0x03, 0x00, 0x00}; // PL_CDR_LE
  param(p, ParameterId::PID_PROTOCOL_VERSION,
        {rtps::PROTOCOLVERSION.major, rtps::PROTOCOLVERSION.minor, 0, 0});
  param(p, ParameterId::PID_VENDORID, {kVendor[0], kVendor[1], 0, 0});
  // The GUID before the locators, as Fast DDS and Cyclone DDS write it (the
  // parser used to stop at the GUID of a participant it knew).
  param(p, ParameterId::PID_PARTICIPANT_GUID,
        guid_of(g_sender, rtps::ENTITYID_BUILD_IN_PARTICIPANT));
  for (const auto &ip : ips) {
    param(p, ParameterId::PID_DEFAULT_UNICAST_LOCATOR, locator(ip, default_port));
  }
  for (const auto &ip : ips) {
    param(p, ParameterId::PID_METATRAFFIC_UNICAST_LOCATOR, locator(ip, kMetaPort));
  }
  Bytes lease;
  u32(lease, 100);
  u32(lease, 0);
  param(p, ParameterId::PID_PARTICIPANT_LEASE_DURATION, lease);
  Bytes endpoints;
  u32(endpoints, 0x3F); // SPDP + SEDP announcers and detectors
  param(p, ParameterId::PID_BUILTIN_ENDPOINT_SET, endpoints);
  param(p, ParameterId::PID_SENTINEL, {});
  return p;
}

// One of the peer's endpoints; with `ip` it announces its own unicast
// locator, without it none (Cyclone DDS).
Bytes sedp(const rtps::EntityId_t &id, const char *topic, const rtps::Ip4AddressBytes *ip,
           uint32_t port) {
  Bytes p{0x00, 0x03, 0x00, 0x00};
  param(p, ParameterId::PID_ENDPOINT_GUID, guid(id));
  param(p, ParameterId::PID_TOPIC_NAME, string(topic));
  param(p, ParameterId::PID_TYPE_NAME, string(kType));
  Bytes reliability;
  u32(reliability, static_cast<uint32_t>(rtps::ReliabilityKind_t::BEST_EFFORT));
  u32(reliability, 0);
  u32(reliability, 0);
  param(p, ParameterId::PID_RELIABILITY, reliability);
  if (ip != nullptr) {
    param(p, ParameterId::PID_UNICAST_LOCATOR, locator(*ip, port));
  }
  param(p, ParameterId::PID_SENTINEL, {});
  return p;
}

void feed(rtps::Participant *part, const rtps::EntityId_t &writer, const rtps::EntityId_t &reader,
          uint32_t sn, const Bytes &payload) {
  Bytes m{'R',        'T',       'P', 'S', rtps::PROTOCOLVERSION.major, rtps::PROTOCOLVERSION.minor,
          kVendor[0], kVendor[1]};
  m.insert(m.end(), g_sender.id.begin(), g_sender.id.end());
  m.push_back(static_cast<uint8_t>(rtps::SubmessageKind::DATA));
  m.push_back(rtps::FLAG_LITTLE_ENDIAN | rtps::FLAG_DATA_PAYLOAD);
  u16(m, static_cast<uint16_t>(20 + payload.size()));
  u16(m, 0);  // extraFlags
  u16(m, 16); // octetsToInlineQos
  entity(m, reader);
  entity(m, writer);
  u32(m, 0);
  u32(m, sn);
  m.insert(m.end(), payload.begin(), payload.end());
  part->newMessage(m.data(), static_cast<rtps::DataSize_t>(m.size()));
}

struct Found {
  rtps::EntityId_t id;
  rtps::LocatorIPv4 locator;
  int count = 0; // proxies of the peer at this endpoint
};

// The locator `writer` sends to for the peer's reader `id`.
Found writer_proxy(rtps::Writer *writer, const rtps::EntityId_t &id) {
  Found f{id, {}, 0};
  writer->dumpAllProxies(
      [](const rtps::Writer *, const rtps::ReaderProxy &proxy, void *arg) {
        auto *found = static_cast<Found *>(arg);
        if (proxy.remoteReaderGuid.prefix == kPeer) {
          ++found->count;
          if (proxy.remoteReaderGuid.entityId == found->id) {
            found->locator = proxy.remoteLocator;
          }
        }
      },
      &f);
  return f;
}

// The locator `reader` sends to (ACKNACKs) for the peer's writer `id`.
Found reader_proxy(rtps::Reader *reader, const rtps::EntityId_t &id) {
  Found f{id, {}, 0};
  reader->dumpAllProxies(
      [](const rtps::Reader *, const rtps::WriterProxy &proxy, void *arg) {
        auto *found = static_cast<Found *>(arg);
        if (proxy.remoteWriterGuid.prefix == kPeer) {
          ++found->count;
          if (proxy.remoteWriterGuid.entityId == found->id) {
            found->locator = proxy.remoteLocator;
          }
        }
      },
      &f);
  return f;
}

bool is(const rtps::LocatorIPv4 &l, const rtps::Ip4AddressBytes &ip, uint32_t port) {
  return l.isValid() && l.address == ip && l.port == port;
}

void print(const char *what, const rtps::LocatorIPv4 &l) {
  std::printf("  %-44s %d.%d.%d.%d:%u\n", what, l.address[0], l.address[1], l.address[2],
              l.address[3], static_cast<unsigned>(l.port));
}

struct Fixture {
  rtps::Participant *part = nullptr;
  rtps::Writer *out = nullptr; // matched to the peer's reader
  rtps::Reader *in = nullptr;  // matched to the peer's writer (no locator of its own)
  uint32_t spdp_sn = 0;
  uint32_t sub_sn = 0; // the peer's SEDP subscriptions writer
  uint32_t pub_sn = 0; // the peer's SEDP publications writer

  void announce(const std::vector<rtps::Ip4AddressBytes> &ips, uint32_t default_port = kUserPort) {
    feed(part, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
         rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, ++spdp_sn, spdp(ips, default_port));
  }
  void announce_reader(const rtps::Ip4AddressBytes &ip, uint32_t port) {
    feed(part, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
         rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, ++sub_sn,
         sedp(kPeerReader, kOutTopic, &ip, port));
  }
  void announce_writer() { // no locator of its own
    feed(part, rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
         rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER, ++pub_sn,
         sedp(kPeerWriter, kInTopic, nullptr, 0));
  }
  void announce_late_writer(const rtps::Ip4AddressBytes &ip) {
    feed(part, rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
         rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER, ++pub_sn,
         sedp(kPeerLateWriter, kLateTopic, &ip, kLatePort));
  }

  // Everything we hold for the peer sends to `ip` (metatraffic on kMetaPort,
  // the user reader on `reader_port`, the user writer's ACKNACKs on kUserPort),
  // and each endpoint holds exactly one proxy of it: nothing was unmatched.
  bool holds(const rtps::Ip4AddressBytes &ip, uint32_t reader_port,
             uint32_t default_port = kUserPort) const {
    const rtps::ParticipantProxyData *proxy = part->findRemoteParticipant(kPeer);
    CHECK(proxy != nullptr, "the peer is known");
    bool meta = false;
    bool user = false;
    for (const auto &l : proxy->m_metatrafficUnicastLocatorList) {
      meta = meta || is(l, ip, kMetaPort);
    }
    for (const auto &l : proxy->m_defaultUnicastLocatorList) {
      user = user || is(l, ip, default_port);
    }
    CHECK(meta, "the participant's metatraffic locators list the new address");
    CHECK(user, "the participant's default locators list the new address");

    struct BuiltinWriter {
      rtps::EntityId_t local, remote;
    };
    const BuiltinWriter writers[] = {
        {rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
         rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER},
        {rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
         rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER},
    };
    for (const auto &w : writers) {
      const Found f = writer_proxy(part->getWriter(w.local), w.remote);
      print("SEDP writer -> peer's SEDP reader", f.locator);
      CHECK(f.count == 1, "one proxy of the peer at our SEDP writer");
      CHECK(is(f.locator, ip, kMetaPort), "our SEDP writer sends to the new address");
    }
    struct BuiltinReader {
      rtps::EntityId_t local, remote;
    };
    const BuiltinReader readers[] = {
        {rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER,
         rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER},
        {rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER,
         rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER},
    };
    for (const auto &r : readers) {
      const Found f = reader_proxy(part->getReader(r.local), r.remote);
      print("SEDP reader -> peer's SEDP writer (ACKNACK)", f.locator);
      CHECK(f.count == 1, "one proxy of the peer at our SEDP reader");
      CHECK(is(f.locator, ip, kMetaPort), "our SEDP reader acknowledges to the new address");
    }

    const Found r = writer_proxy(out, kPeerReader);
    print("user writer -> peer's reader", r.locator);
    CHECK(r.count == 1, "our writer still holds the peer's reader, once");
    CHECK(is(r.locator, ip, reader_port), "our writer sends to the new address");
    const Found w = reader_proxy(in, kPeerWriter);
    print("user reader -> peer's writer (default locator)", w.locator);
    CHECK(w.count == 1, "our reader still holds the peer's writer, once");
    CHECK(is(w.locator, ip, default_port), "our reader's ACKNACKs go to the new address");
    return true;
  }
};

bool run_checks() {
  rtps::Domain domain(loopback(1));
  rtps::Participant *part = domain.createParticipant();
  CHECK(part != nullptr, "participant created");
  Fixture fx;
  fx.part = part;
  fx.out = domain.createWriter(*part, kOutTopic, kType, /*reliable=*/false);
  fx.in = domain.createReader(*part, kInTopic, kType, /*reliable=*/false);
  CHECK(fx.out != nullptr && fx.in != nullptr, "endpoints created");

  std::printf("the peer is discovered at 127.0.0.9\n");
  for (int i = 0; i < 3; ++i) {
    fx.announce({loopback(9)});
  }
  fx.announce_reader(loopback(9), kUserPort);
  fx.announce_writer();
  fx.announce_late_writer(loopback(9));
  CHECK(part->findRemoteParticipant(kPeer) != nullptr, "the peer was discovered");
  if (!fx.holds(loopback(9), kUserPort)) {
    return false;
  }

  std::printf("1. it announces 127.0.0.33 (SPDP only)\n");
  fx.announce({loopback(33)});
  if (!fx.holds(loopback(33), kUserPort)) {
    return false;
  }
  rtps::Reader *late = domain.createReader(*part, kLateTopic, kType, /*reliable=*/false);
  CHECK(late != nullptr, "late reader created");
  const Found lf = reader_proxy(late, kPeerLateWriter);
  print("late reader -> peer's late writer (registry)", lf.locator);
  CHECK(lf.count == 1, "a reader created after the move matches the remembered writer");
  CHECK(is(lf.locator, loopback(33), kLatePort),
        "the remembered writer moved to the new address with its own port");

  std::printf("2. a stale announcement and a duplicate do not move it back\n");
  // announce() numbers the datagram spdp_sn + 1. Each is checked on its own,
  // and both carry the old address, so a wrong move back would show.
  const uint32_t newest = fx.spdp_sn;
  fx.spdp_sn = newest - 2; // numbered below the newest, as one delayed in the network
  fx.announce({loopback(9)});
  if (!fx.holds(loopback(33), kUserPort)) {
    return false;
  }
  fx.spdp_sn = newest - 1; // numbered as the newest: a duplicate
  fx.announce({loopback(9)});
  if (!fx.holds(loopback(33), kUserPort)) {
    return false;
  }
  fx.spdp_sn = newest;

  std::printf("3. its reader is re-announced in SEDP with another port\n");
  fx.announce_reader(loopback(33), 7499);
  if (!fx.holds(loopback(33), 7499)) {
    return false;
  }

  std::printf("4. two networks, an off-subnet locator listed first\n");
  const rtps::Ip4AddressBytes other{10, 1, 2, 3};
  fx.announce({other, loopback(44)});
  // The reader announced its own locator at .33, which the peer no longer
  // lists: it follows the participant's default on our subnet, keeping its port.
  if (!fx.holds(loopback(44), 7499)) {
    return false;
  }

  std::printf("5. the same locators in another order: nothing moves\n");
  fx.announce({loopback(44), other});
  if (!fx.holds(loopback(44), 7499)) {
    return false;
  }

  std::printf("6. same address, another default port: what used the default follows it\n");
  fx.announce({loopback(44), other}, 7421);
  // The writer that announced no locator of its own moves to :7421; the
  // reader that announced its own port (7499) keeps it.
  if (!fx.holds(loopback(44), 7499, 7421)) {
    return false;
  }

  std::printf("7. another participant re-announces the peer's reader elsewhere: ignored\n");
  // A participant may announce (and so move) only its own endpoints, as it
  // may dispose only its own: otherwise anyone could redirect the peer's
  // traffic to an address of its choosing.
  const rtps::GuidPrefix_t other_prefix{
      {0x24, 0x6f, 0x28, 0xcc, 0xdd, 2, 0, kVendor[0], kVendor[1], 0, 0x33, 0x44}};
  g_sender = other_prefix;
  for (uint32_t sn = 1; sn <= 3; ++sn) {
    feed(part, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
         rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, sn, spdp({loopback(77)}));
  }
  CHECK(part->findRemoteParticipant(other_prefix) != nullptr, "the other participant is known");
  const rtps::Ip4AddressBytes elsewhere = loopback(77);
  feed(part, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
       rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, 1,
       sedp(kPeerReader, kOutTopic, &elsewhere, 7777));
  g_sender = kPeer;
  if (!fx.holds(loopback(44), 7499, 7421)) {
    return false;
  }

  domain.stop();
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
