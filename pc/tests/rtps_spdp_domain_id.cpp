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
// domain 42 with newMessage(). That we send the right id is covered end to
// end by rtps_domain_id and every discovery test: a participant receiving a
// wrong one would now ignore us.
//
// Exits 0 on success, 1 on the first failed check.

#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <vector>

#include "rtps/entities/Domain.hpp"
#include "rtps/messages/MessageTypes.hpp"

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

// `prefix` announces itself at 127.0.0.<host>, with `domain` as its
// PID_DOMAIN_ID (none if nullopt).
void announce(rtps::Participant *part, const rtps::GuidPrefix_t &prefix, uint8_t host,
              std::optional<uint32_t> domain, uint32_t sn = 1) {
  const auto payload = rtps_crafted::spdp(prefix, {{127, 0, 0, host}}, kMetaPort, kUserPort,
                                          /*lease_s=*/100, domain);
  const auto m = rtps_crafted::message(prefix, rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
                                       rtps::ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, sn, payload);
  part->newMessage(m.data(), static_cast<rtps::DataSize_t>(m.size()));
}

bool run_checks() {
  rtps::DomainConfig config;
  config.domain_id = kDomain;
  rtps::Domain domain({127, 0, 0, 1}, config);
  rtps::Participant *part = domain.createParticipant();
  CHECK(part != nullptr, "participant created");
  CHECK(part->m_domainId == kDomain, "the participant runs on domain 42");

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
