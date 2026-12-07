// SPDP announcements from another domain are ignored (PID_DOMAIN_ID).
//
// Domains are otherwise kept apart only by port number: an announcement
// delivered to this domain's port anyway - a static peer list, a relay, a
// misconfigured peer - used to be accepted whatever domain it came from. A
// participant now announces its domain (PID_DOMAIN_ID) and ignores one that
// names another; one that leaves it out (older espp, some other stacks) is
// taken to be on ours, as RTPS 2.5 9.6.2.2 and Cyclone DDS / Fast DDS do.
//
// Hand-crafted announcements (rtps_crafted.hpp) fed to a participant on
// domain 42 with newMessage(), and the participant's own announcement parsed
// back: it must carry PID_DOMAIN_ID, since receivers accept an announcement
// without one (a wrong value also fails rtps_domain_id end to end).
//
// Exits 0 on success, 1 on the first failed check.

#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <vector>

#include "rtps/discovery/ParticipantProxyData.hpp"
#include "rtps/entities/Domain.hpp"
#include "rtps/messages/MessageTypes.hpp"
#include "rtps/utils/CdrBuffer.hpp"

#include "rtps_crafted.hpp"

namespace {

#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                                          \
      return false;                                                                                \
    }                                                                                              \
  } while (0)

constexpr rtps::DomainId_t kDomain = 42;
constexpr uint32_t kMetaPort = 7410;
constexpr uint32_t kUserPort = 7411;
const std::array<uint8_t, 2> kVendor = rtps::Config::VENDOR_ID.vendorId;

rtps::GuidPrefix_t peer(uint8_t n) {
  return {{0x24, 0x6f, 0x28, 0xaa, 0xbb, n, 0, kVendor[0], kVendor[1], 0, 0x11, 0x22}};
}

// Feeds `payload` to `part` as `prefix`'s SPDP DATA numbered `sn`.
void feed(rtps::Participant *part, const rtps::GuidPrefix_t &prefix,
          const rtps_crafted::Bytes &payload, uint32_t sn) {
  const auto m = rtps_crafted::message(prefix, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
                                       rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, sn, payload);
  part->newMessage(m.data(), static_cast<rtps::DataSize_t>(m.size()));
}

// `prefix` announces itself at 127.0.0.<host>, with `domain` as its
// PID_DOMAIN_ID (none if nullopt).
void announce(rtps::Participant *part, const rtps::GuidPrefix_t &prefix, uint8_t host,
              std::optional<uint32_t> domain, uint32_t sn = 1) {
  feed(part, prefix,
       rtps_crafted::spdp(prefix, {{127, 0, 0, host}}, kMetaPort, kUserPort, /*lease_s=*/100,
                          domain),
       sn);
}

// `prefix` announces itself with a raw PID_DOMAIN_ID parameter of `value`
// (any length) as its first parameter.
void announce_raw_domain(rtps::Participant *part, const rtps::GuidPrefix_t &prefix, uint8_t host,
                         const rtps_crafted::Bytes &value) {
  auto payload = rtps_crafted::spdp(prefix, {{127, 0, 0, host}}, kMetaPort, kUserPort);
  rtps_crafted::Bytes param{0x0f, 0x00, static_cast<uint8_t>(value.size()), 0x00};
  param.insert(param.end(), value.begin(), value.end());
  payload.insert(payload.begin() + 4, param.begin(), param.end()); // after the encapsulation
  feed(part, prefix, payload, 1);
}

bool run_checks() {
  rtps::DomainConfig config;
  config.domain_id = kDomain;
  rtps::Domain domain({127, 0, 0, 1}, config);
  rtps::Participant *part = domain.createParticipant();
  CHECK(part != nullptr, "participant created");
  CHECK(part->m_domainId == kDomain, "the participant runs on domain 42");

  std::printf("our own announcement carries PID_DOMAIN_ID 42\n");
  {
    const auto own = part->getSPDPAgent().announcementPayload();
    CHECK(own.size() > 4, "the announcement was built");
    rtps::CdrReader reader(rtps::asBytes(own.data(), own.size()), std::endian::little);
    rtps::skipBytes(reader, 4); // PL_CDR_LE encapsulation
    rtps::ParticipantProxyData parsed;
    CHECK(parsed.readFromBuffer(reader, part), "our announcement parses");
    CHECK(parsed.m_domainId.has_value(), "it carries PID_DOMAIN_ID");
    CHECK(*parsed.m_domainId == kDomain, "with our domain id");
  }

  std::printf("a peer announcing domain 43 is ignored\n");
  announce(part, peer(1), 9, 43);
  CHECK(part->findRemoteParticipant(peer(1)) == nullptr, "domain 43's participant was ignored");

  std::printf("only the whole id counts: 42 + 256 is another domain\n");
  announce(part, peer(2), 10, kDomain + 256u);
  CHECK(part->findRemoteParticipant(peer(2)) == nullptr, "domain 298's participant was ignored");

  std::printf("a peer announcing domain 42 is discovered\n");
  announce(part, peer(3), 11, kDomain);
  CHECK(part->findRemoteParticipant(peer(3)) != nullptr, "domain 42's participant was discovered");

  std::printf("a peer that leaves PID_DOMAIN_ID out is taken to be on ours\n");
  announce(part, peer(4), 12, std::nullopt);
  CHECK(part->findRemoteParticipant(peer(4)) != nullptr,
        "the participant without a domain id was discovered");

  std::printf("a PID_DOMAIN_ID shorter than four bytes makes the announcement malformed\n");
  announce_raw_domain(part, peer(5), 14, {});
  CHECK(part->findRemoteParticipant(peer(5)) == nullptr, "the malformed announcement was dropped");

  std::printf("bytes past a PID_DOMAIN_ID's four are skipped, not read as parameters\n");
  announce_raw_domain(part, peer(6), 15, {kDomain, 0, 0, 0, 0xff, 0xff, 0xff, 0xff});
  CHECK(part->findRemoteParticipant(peer(6)) != nullptr,
        "the participant with a padded domain id was discovered");

  std::printf("a known peer's later announcement naming another domain is ignored\n");
  announce(part, peer(3), 13, 43, /*sn=*/2);
  const rtps::ParticipantProxyData *known = part->findRemoteParticipant(peer(3));
  CHECK(known != nullptr, "the peer is still known");
  CHECK(known->m_metatrafficUnicastLocatorList[0].address == (rtps::Ip4AddressBytes{127, 0, 0, 11}),
        "its locators did not follow the other domain's announcement");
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
