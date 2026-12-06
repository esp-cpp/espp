// Hand-crafted RTPS datagrams for tests that play a peer participant by hand:
// its SPDP announcement, the SEDP announcement of one of its endpoints, and a
// message carrying one DATA submessage. Little-endian, RTPS 2.5 wire format.
// Used by rtps_peer_locator_change.cpp (fed to a participant in process) and
// rtps_interop_mover.cpp (sent over UDP to a device).

#pragma once

#include <cstdint>
#include <cstring>
#include <optional>
#include <vector>

#include "rtps/common/Locator.hpp"
#include "rtps/common/types.hpp"
#include "rtps/config.hpp"
#include "rtps/messages/MessageTypes.hpp"

namespace rtps_crafted {

using Bytes = std::vector<uint8_t>;
using rtps::SMElement::ParameterId;

inline void u16(Bytes &p, uint16_t v) {
  p.push_back(v & 0xFF);
  p.push_back(v >> 8);
}
inline void u32(Bytes &p, uint32_t v) {
  for (int i = 0; i < 4; ++i) {
    p.push_back((v >> (8 * i)) & 0xFF);
  }
}
inline void entity(Bytes &p, const rtps::EntityId_t &id) {
  p.insert(p.end(), id.entityKey.begin(), id.entityKey.end());
  p.push_back(static_cast<uint8_t>(id.entityKind));
}
inline void param(Bytes &p, ParameterId pid, const Bytes &value) {
  u16(p, static_cast<uint16_t>(pid));
  u16(p, static_cast<uint16_t>(value.size()));
  p.insert(p.end(), value.begin(), value.end());
}
inline Bytes guid(const rtps::GuidPrefix_t &prefix, const rtps::EntityId_t &id) {
  Bytes v(prefix.id.begin(), prefix.id.end());
  entity(v, id);
  return v;
}
inline Bytes locator(const rtps::Ip4AddressBytes &ip, uint32_t port) {
  Bytes v;
  u32(v, static_cast<uint32_t>(rtps::LocatorKind_t::LOCATOR_KIND_UDPv4));
  u32(v, port);
  v.insert(v.end(), 12, 0);
  v.insert(v.end(), ip.begin(), ip.end());
  return v;
}
inline Bytes string(const char *s) {
  Bytes v;
  u32(v, static_cast<uint32_t>(std::strlen(s) + 1));
  v.insert(v.end(), s, s + std::strlen(s) + 1);
  v.resize((v.size() + 3) & ~size_t{3});
  return v;
}

/// A participant announcement: its unicast locators (metatraffic and default)
/// on each of `ips`, in that order, and the SPDP and SEDP builtin endpoints;
/// with `domain`, its PID_DOMAIN_ID (left out otherwise, as by older peers).
inline Bytes spdp(const rtps::GuidPrefix_t &prefix, const std::vector<rtps::Ip4AddressBytes> &ips,
                  uint32_t meta_port, uint32_t default_port, uint32_t lease_s = 100,
                  std::optional<uint32_t> domain = std::nullopt) {
  const auto vendor = rtps::Config::VENDOR_ID.vendorId;
  Bytes p{0x00, 0x03, 0x00, 0x00}; // PL_CDR_LE
  param(p, ParameterId::PID_PROTOCOL_VERSION,
        {rtps::PROTOCOLVERSION.major, rtps::PROTOCOLVERSION.minor, 0, 0});
  param(p, ParameterId::PID_VENDORID, {vendor[0], vendor[1], 0, 0});
  if (domain.has_value()) {
    Bytes id;
    u32(id, *domain);
    param(p, ParameterId::PID_DOMAIN_ID, id);
  }
  // The GUID before the locators, as Fast DDS and Cyclone DDS write it.
  param(p, ParameterId::PID_PARTICIPANT_GUID, guid(prefix, rtps::ENTITYID_BUILD_IN_PARTICIPANT));
  for (const auto &ip : ips) {
    param(p, ParameterId::PID_DEFAULT_UNICAST_LOCATOR, locator(ip, default_port));
  }
  for (const auto &ip : ips) {
    param(p, ParameterId::PID_METATRAFFIC_UNICAST_LOCATOR, locator(ip, meta_port));
  }
  Bytes lease;
  u32(lease, lease_s);
  u32(lease, 0);
  param(p, ParameterId::PID_PARTICIPANT_LEASE_DURATION, lease);
  Bytes endpoints;
  u32(endpoints, 0x3F); // SPDP + SEDP announcers and detectors
  param(p, ParameterId::PID_BUILTIN_ENDPOINT_SET, endpoints);
  param(p, ParameterId::PID_SENTINEL, {});
  return p;
}

/// The SEDP announcement of the endpoint `id` (best effort); with `ip` it
/// announces its own unicast locator, without it none (as Cyclone DDS does).
inline Bytes sedp(const rtps::GuidPrefix_t &prefix, const rtps::EntityId_t &id, const char *topic,
                  const char *type, const rtps::Ip4AddressBytes *ip, uint32_t port) {
  Bytes p{0x00, 0x03, 0x00, 0x00};
  param(p, ParameterId::PID_ENDPOINT_GUID, guid(prefix, id));
  param(p, ParameterId::PID_TOPIC_NAME, string(topic));
  param(p, ParameterId::PID_TYPE_NAME, string(type));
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

/// An RTPS message from `prefix` carrying one DATA submessage: `payload` as
/// change `sn` of `writer`, addressed to `reader`.
inline Bytes message(const rtps::GuidPrefix_t &prefix, const rtps::EntityId_t &writer,
                     const rtps::EntityId_t &reader, uint32_t sn, const Bytes &payload) {
  const auto vendor = rtps::Config::VENDOR_ID.vendorId;
  Bytes m{'R',       'T',      'P', 'S', rtps::PROTOCOLVERSION.major, rtps::PROTOCOLVERSION.minor,
          vendor[0], vendor[1]};
  m.insert(m.end(), prefix.id.begin(), prefix.id.end());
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
  return m;
}

} // namespace rtps_crafted
