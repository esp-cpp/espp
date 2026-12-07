// Deleting a local endpoint hands its remote endpoints to the other local
// endpoints on the topic.
//
// A remote endpoint matches every compatible local endpoint when it is
// announced, and is remembered in the registry of known remote endpoints for
// local endpoints created later. With static storage (the embedded profile)
// that registry can be full: the remote endpoint is then matched but not
// remembered, so a second local endpoint on the topic created afterwards does
// not get it. Deleting the first local endpoint puts its remote endpoints back
// in the registry (SEDPAgent::deleteWriter / deleteReader), and the registry
// is now walked once its slot is cleared, so the second one takes them. The
// walk used to come only from the next walk for any other reason - once any
// peer's dispose, now only a dispose that frees a proxy - so possibly never.
//
// Hand-crafted datagrams through Participant::newMessage; no network. Two
// forms, as in rtps_proxy_pool_full_match:
//  - static storage: the remote reader R does not fit in the full registry,
//    so the second local writer created after it does not get it; deleting
//    the first writer (after a dispose made room) walks the registry once and
//    the second writer takes R.
//  - dynamic storage (every host build): the registry grows, so the second
//    writer gets R at once; deleting the first still walks the registry once
//    and the second keeps R.
// The same for a remote writer and two local readers.
//
// Exits 0 on success, 1 on the first failed check.

#include <algorithm>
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
constexpr rtps::DomainId_t kDomain = 118; // its own domain: the walk counter is process-wide
constexpr const char *kType = "DeleteType";

#ifdef RTPS_STORAGE_DYNAMIC
constexpr bool kRegistryGrows = true;
#else
constexpr bool kRegistryGrows = false;
#endif

// A dispose: inline QoS with KEY_HASH (the endpoint) and STATUS_INFO disposed.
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

// The peer's two SEDP writers, each numbering its DATAs.
struct Peer {
  rtps::Participant *part;
  rtps::GuidPrefix_t prefix;
  uint32_t pub_sn = 0;
  uint32_t sub_sn = 0;

  void announce_writer(const rtps::EntityId_t &id, const char *topic) {
    feed(part, message(prefix, rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER, ++pub_sn,
                       sedp(prefix, id, topic, kType, &kIp, 7411)));
  }
  void announce_reader(const rtps::EntityId_t &id, const char *topic) {
    feed(part, message(prefix, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, ++sub_sn,
                       sedp(prefix, id, topic, kType, &kIp, 7411)));
  }
  void dispose_writer(const rtps::EntityId_t &id) {
    feed(part, dispose(prefix, rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER, ++pub_sn,
                       rtps::Guid_t{prefix, id}));
  }
  void dispose_reader(const rtps::EntityId_t &id) {
    feed(part, dispose(prefix, rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER,
                       rtps::ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER, ++sub_sn,
                       rtps::Guid_t{prefix, id}));
  }
};

bool run_checks() {
  rtps::DomainConfig config;
  config.domain_id = kDomain;
  rtps::Domain domain(kIp, config);
  rtps::Participant *part = domain.createParticipant();
  CHECK(part != nullptr, "createParticipant");

  constexpr const char *kWriterTopic = "local_writers_topic";
  constexpr const char *kReaderTopic = "local_readers_topic";
  rtps::Writer *first_writer = domain.createWriter(*part, kWriterTopic, kType, false, false);
  rtps::Reader *first_reader = domain.createReader(*part, kReaderTopic, kType, false, {0, 0, 0, 0});
  CHECK(first_writer != nullptr && first_reader != nullptr, "first local endpoints created");

  Peer peer{part, {{0x01, 0x0f, 0xaa, 0xbb, 0xcc, 0xdd, 0, 0, 0, 0, 0, 1}}};
  feed(part, message(peer.prefix, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
                     rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, 1,
                     spdp(peer.prefix, {kIp}, 7410, 7411)));
  CHECK(part->getRemoteParticipantCount() == 1, "peer discovered");

  // Fill both registries with endpoints on topics nobody here uses.
  const auto readers_cap = static_cast<int>(rtps::Config::MAX_NUM_UNMATCHED_REMOTE_READERS);
  const auto writers_cap = static_cast<int>(rtps::Config::MAX_NUM_UNMATCHED_REMOTE_WRITERS);
  const auto filler_reader = [](int n) {
    return endpoint_id(0x1000 + n, rtps::EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY);
  };
  const auto filler_writer = [](int n) {
    return endpoint_id(0x2000 + n, rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY);
  };
  std::vector<std::string> topics;
  for (int n = 0; n < std::max(readers_cap, writers_cap); ++n) {
    topics.push_back("filler_" + std::to_string(n));
  }
  for (int n = 0; n < readers_cap; ++n) {
    peer.announce_reader(filler_reader(n), topics[n].c_str());
  }
  for (int n = 0; n < writers_cap; ++n) {
    peer.announce_writer(filler_writer(n), topics[n].c_str());
  }

  // The remote reader and writer of interest: matched at once, but (static
  // storage) not remembered.
  const auto remote_reader = endpoint_id(1, rtps::EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY);
  const auto remote_writer = endpoint_id(2, rtps::EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY);
  const rtps::Guid_t remote_reader_guid{peer.prefix, remote_reader};
  const rtps::Guid_t remote_writer_guid{peer.prefix, remote_writer};
  peer.announce_reader(remote_reader, kWriterTopic);
  peer.announce_writer(remote_writer, kReaderTopic);
  CHECK(first_writer->isProxy(remote_reader_guid), "the remote reader matched the first writer");
  CHECK(first_reader->isProxy(remote_writer_guid), "the remote writer matched the first reader");

  std::printf("a second local endpoint on each topic\n");
  rtps::Writer *second_writer = domain.createWriter(*part, kWriterTopic, kType, false, false);
  rtps::Reader *second_reader =
      domain.createReader(*part, kReaderTopic, kType, false, {0, 0, 0, 0});
  CHECK(second_writer != nullptr && second_reader != nullptr, "second local endpoints created");
  CHECK(second_writer->isProxy(remote_reader_guid) == kRegistryGrows,
        "the second writer has the remote reader only if the registry held it");
  CHECK(second_reader->isProxy(remote_writer_guid) == kRegistryGrows,
        "the second reader has the remote writer only if the registry held it");

  // Make room in the registries: the deletions below put the remote endpoints
  // back. These disposes free no proxy, so they walk nothing.
  const uint32_t before_disposes = walks();
  peer.dispose_reader(filler_reader(0));
  peer.dispose_writer(filler_writer(0));
  CHECK(walks() == before_disposes, "a dispose that freed no proxy walked nothing");

  std::printf("deleting the first writer hands its remote reader to the second\n");
  uint32_t before = walks();
  CHECK(domain.deleteWriter(*part, first_writer), "deleteWriter");
  CHECK(walks() == before + 1, "the deletion walked the registry once");
  CHECK(second_writer->isProxy(remote_reader_guid), "the second writer has the remote reader");

  std::printf("deleting the first reader hands its remote writer to the second\n");
  before = walks();
  CHECK(domain.deleteReader(*part, first_reader), "deleteReader");
  CHECK(walks() == before + 1, "the deletion walked the registry once");
  CHECK(second_reader->isProxy(remote_writer_guid), "the second reader has the remote writer");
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
