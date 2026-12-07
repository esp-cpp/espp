// A peer's dispose of an endpoint that never matched here must not walk the
// known remote endpoint registries.
//
// The walk (SEDPAgent::matchKnownRemoteEndpoints) lets a remote endpoint that
// found a local endpoint's proxy pool full take a slot that came free; it runs
// every remembered remote endpoint against every local one, with the SEDP
// agent's and the participant's mutexes held. A ROS 2 process that shuts down
// disposes every endpoint it has (parameter services, rosout, actions), and a
// device that shares a topic or two with it matched nearly none of them: with
// the registries full, walking on each such dispose kept a receive worker busy
// for seconds and delayed the user traffic waiting for those mutexes. The walk
// frees nothing to take then, so it is skipped; a dispose of a matched
// endpoint still walks (rtps_proxy_pool_full_match checks the waiting endpoint
// takes the freed slot).
//
// Counts walks with Diagnostics::SEDP::known_endpoint_match_walks:
//  1. Disposes of remote writers and readers that matched nothing: no walk,
//     and they leave the registry (a reader created later on such a topic
//     matches nothing).
//  2. A dispose of an endpoint nobody announced: no walk.
//  3. The dispose of a matched remote writer, then of a matched remote reader:
//     one walk each, and each is unmatched.
//
// The counter is process-wide, so the test runs on a domain of its own: a
// participant elsewhere on domain 0 that left mid-test would walk too.
//
// Exits 0 on success, 1 on the first failed check.

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "rtps/entities/Domain.hpp"
#include "rtps/entities/Reader.hpp"
#include "rtps/entities/Writer.hpp"
#include "rtps/messages/MessageTypes.hpp"
#include "rtps/utils/Diagnostics.hpp"
#include "rtps_crafted.hpp"

namespace {

using namespace rtps_crafted;

#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                                          \
      return false;                                                                                \
    }                                                                                              \
  } while (0)

constexpr rtps::Ip4AddressBytes kIp{127, 0, 0, 1};
constexpr rtps::DomainId_t kDomain = 117; // no other test uses it
constexpr const char *kShared = "shared_topic";
constexpr const char *kType = "SharedType";
constexpr int kUnmatched = 20; // remote writers and readers each

// A dispose as Fast DDS, Cyclone DDS and this engine send it: inline QoS with
// KEY_HASH (the endpoint) and STATUS_INFO disposed, no payload.
Bytes dispose(const rtps::GuidPrefix_t &prefix, const rtps::EntityId_t &writer,
              const rtps::EntityId_t &reader, uint32_t sn, const rtps::Guid_t &endpoint) {
  Bytes qos;
  param(qos, ParameterId::PID_KEY_HASH, guid(endpoint.prefix, endpoint.entityId));
  param(qos, ParameterId::PID_STATUS_INFO, {0, 0, 0, 0x01});
  param(qos, ParameterId::PID_SENTINEL, {});
  const auto vendor = rtps::Config::VENDOR_ID.vendorId;
  Bytes m{'R',       'T',      'P', 'S', rtps::PROTOCOLVERSION.major, rtps::PROTOCOLVERSION.minor,
          vendor[0], vendor[1]};
  m.insert(m.end(), prefix.id.begin(), prefix.id.end());
  m.push_back(static_cast<uint8_t>(rtps::SubmessageKind::DATA));
  m.push_back(rtps::FLAG_LITTLE_ENDIAN | rtps::FLAG_INLINE_QOS);
  u16(m, static_cast<uint16_t>(20 + qos.size()));
  u16(m, 0);  // extraFlags
  u16(m, 16); // octetsToInlineQos
  entity(m, reader);
  entity(m, writer);
  u32(m, 0);
  u32(m, sn);
  m.insert(m.end(), qos.begin(), qos.end());
  return m;
}

void feed(rtps::Participant *part, const Bytes &m) {
  part->newMessage(m.data(), static_cast<rtps::DataSize_t>(m.size()));
}

rtps::EntityId_t endpoint_id(int n, rtps::EntityKind_t kind) {
  return {{0x00, static_cast<uint8_t>(n >> 8), static_cast<uint8_t>(n & 0xFF)}, kind};
}

uint32_t walks() { return rtps::Diagnostics::SEDP::known_endpoint_match_walks.load(); }

bool run_checks() {
  rtps::DomainConfig config;
  config.domain_id = kDomain;
  rtps::Domain domain(kIp, config);
  rtps::Participant *part = domain.createParticipant();
  CHECK(part != nullptr, "createParticipant");
  // The local endpoints first: each creation walks the registry itself.
  rtps::Reader *reader = domain.createReader(*part, kShared, kType, false, {0, 0, 0, 0});
  rtps::Writer *writer = domain.createWriter(*part, kShared, kType, false, false);
  CHECK(reader != nullptr && writer != nullptr, "local endpoints created");

  const rtps::GuidPrefix_t peer{{0x01, 0x0f, 0xaa, 0xbb, 0xcc, 0xdd, 0, 0, 0, 0, 0, 1}};
  feed(part,
       message(peer, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
               rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, 1, spdp(peer, {kIp}, 7410, 7411)));
  CHECK(part->getRemoteParticipantCount() == 1, "peer discovered");

  uint32_t pub_sn = 0; // the peer's SEDP publications writer
  uint32_t sub_sn = 0; // and its subscriptions writer
  const auto announce_writer = [&](const rtps::EntityId_t &id, const char *topic) {
    feed(part, message(peer, rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER, ++pub_sn,
                       sedp(peer, id, topic, kType, &kIp, 7411)));
  };
  const auto announce_reader = [&](const rtps::EntityId_t &id, const char *topic) {
    feed(part, message(peer, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, ++sub_sn,
                       sedp(peer, id, topic, kType, &kIp, 7411)));
  };
  const auto dispose_writer = [&](const rtps::EntityId_t &id) {
    feed(part, dispose(peer, rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER, ++pub_sn,
                       rtps::Guid_t{peer, id}));
  };
  const auto dispose_reader = [&](const rtps::EntityId_t &id) {
    feed(part, dispose(peer, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, ++sub_sn,
                       rtps::Guid_t{peer, id}));
  };

  const auto matched_writer = endpoint_id(1, rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY);
  const auto matched_reader = endpoint_id(2, rtps::EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY);
  announce_writer(matched_writer, kShared);
  announce_reader(matched_reader, kShared);
  CHECK(reader->getProxiesCount() == 1 && writer->getProxiesCount() == 1,
        "the peer's endpoints on the shared topic matched");

  std::vector<std::string> topics;
  for (int n = 0; n < kUnmatched; ++n) {
    topics.push_back("unmatched_" + std::to_string(n));
  }
  const auto unmatched_writer = [](int n) {
    return endpoint_id(0x100 + n, rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY);
  };
  const auto unmatched_reader = [](int n) {
    return endpoint_id(0x200 + n, rtps::EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY);
  };
  for (int n = 0; n < kUnmatched; ++n) {
    announce_writer(unmatched_writer(n), topics[n].c_str());
    announce_reader(unmatched_reader(n), topics[n].c_str());
  }

  std::printf("1. disposes of endpoints that matched nothing: no walk\n");
  const uint32_t before = walks();
  for (int n = 0; n < kUnmatched; ++n) {
    dispose_writer(unmatched_writer(n));
    dispose_reader(unmatched_reader(n));
  }
  CHECK(walks() == before, "no dispose of an unmatched endpoint walked the registry");
  CHECK(reader->getProxiesCount() == 1 && writer->getProxiesCount() == 1,
        "the matched endpoints are untouched");

  std::printf("2. a dispose of an endpoint nobody announced: no walk\n");
  dispose_writer(endpoint_id(0x300, rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY));
  CHECK(walks() == before, "an unknown endpoint's dispose did not walk the registry");

  std::printf("3. a dispose of a matched endpoint frees a proxy: one walk each\n");
  dispose_writer(matched_writer);
  CHECK(reader->getProxiesCount() == 0, "the matched remote writer is unmatched");
  CHECK(walks() == before + 1, "its dispose walked the registry once");
  dispose_reader(matched_reader);
  CHECK(writer->getProxiesCount() == 0, "the matched remote reader is unmatched");
  CHECK(walks() == before + 2, "its dispose walked the registry once");

  std::printf("the unmatched disposes cleared the registry\n");
  rtps::Reader *late_reader =
      domain.createReader(*part, topics[0].c_str(), kType, false, {0, 0, 0, 0});
  rtps::Writer *late_writer = domain.createWriter(*part, topics[0].c_str(), kType, false, false);
  CHECK(late_reader != nullptr && late_writer != nullptr, "late endpoints created");
  CHECK(late_reader->getProxiesCount() == 0, "a disposed remote writer is not matched later");
  CHECK(late_writer->getProxiesCount() == 0, "a disposed remote reader is not matched later");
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
