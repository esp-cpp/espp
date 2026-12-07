/*
The MIT License
Copyright (c) 2019 Lehrstuhl Informatik 11 - RWTH Aachen University
Modifications Copyright (c) 2026 ATDev
Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:
The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.
THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE

This file is part of embeddedRTPS.

Author: i11 - Embedded Software, RWTH Aachen University
*/

#ifndef RTPS_UDP_UTILS_H
#define RTPS_UDP_UTILS_H

#include "rtps/config.hpp"

#include <array>

namespace rtps {
namespace {
const uint16_t PB = 7400; // Port Base Number
const uint16_t DG = 250;  // DomainId Gain
const uint16_t PG = 2;    // ParticipantId Gain
// Additional Offsets
const uint16_t D0 = 0;  // Builtin multicast
const uint16_t D1 = 10; // Builtin unicast
const uint16_t D2 = 1;  // User multicast
const uint16_t D3 = 11; // User unicast
} // namespace

constexpr std::array<uint8_t, 4> transformIP4ToU32(uint8_t MSB, uint8_t p2, uint8_t p1,
                                                   uint8_t LSB) {
  return {MSB, p2, p1, LSB};
}

// Every port helper takes the domain id: each Domain carries its own
// (DomainConfig::domain_id, Config::DOMAIN_ID unless set), so one process can
// run participants on several domains.

/// The first port of a domain's 250-port block (RTPS 2.5 9.6.1.1).
constexpr Ip4Port_t getDomainPortBase(DomainId_t domainId) { return PB + DG * domainId; }

constexpr Ip4Port_t getBuiltInUnicastPort(DomainId_t domainId, ParticipantId_t participantId) {
  return getDomainPortBase(domainId) + D1 + PG * participantId;
}

constexpr Ip4Port_t getBuiltInMulticastPort(DomainId_t domainId) {
  return getDomainPortBase(domainId) + D0;
}

constexpr Ip4Port_t getUserUnicastPort(DomainId_t domainId, ParticipantId_t participantId) {
  return getDomainPortBase(domainId) + D3 + PG * participantId;
}

constexpr Ip4Port_t getUserMulticastPort(DomainId_t domainId) {
  return getDomainPortBase(domainId) + D2;
}

/// Whether participant `participantId`'s unicast ports stay inside its domain's
/// 250-port block and below 65536. The user-unicast port (D3 + PG * id) is the
/// larger of the two, so it decides; the sum is taken wide, as 16-bit ports
/// would wrap (domain 232's block starts at 65400: participant 63 would get
/// 65536 and 65537, i.e. ports 0 and 1).
constexpr bool participantPortsFit(DomainId_t domainId, ParticipantId_t participantId) {
  const uint32_t offset = uint32_t{D3} + uint32_t{PG} * participantId;
  const uint32_t base = uint32_t{PB} + uint32_t{DG} * domainId;
  return offset < DG && base + offset <= 65535u;
}

constexpr bool isUserPort(Ip4Port_t port) {
  return (port & 1) == 1;
} // really useful? There may be other user ports than just odd ones?

inline bool isMetaMultiCastPort(DomainId_t domainId, Ip4Port_t port) {
  const auto idWithoutBase = port - getDomainPortBase(domainId);
  return idWithoutBase == D0;
}

inline bool isUserMultiCastPort(DomainId_t domainId, Ip4Port_t port) {
  const auto idWithoutBase = port - getDomainPortBase(domainId);
  return (idWithoutBase >= D2 && idWithoutBase < D1);
}

/// Either multicast port of the domain. Defined by the two above, so it cannot
/// overlap the unicast ports: offset D1 (10) is participant 0's builtin
/// unicast port.
inline bool isMultiCastPort(DomainId_t domainId, Ip4Port_t port) {
  return isMetaMultiCastPort(domainId, port) || isUserMultiCastPort(domainId, port);
}

inline bool isZeroAddress(const std::array<uint8_t, 4> &address) {
  return address[0] == 0 && address[1] == 0 && address[2] == 0 && address[3] == 0;
}

inline bool isMulticastAddress(const std::array<uint8_t, 4> &address) {
  return address[0] >= 224 && address[0] <= 239;
}

inline ParticipantId_t getParticipantIdFromUnicastPort(DomainId_t domainId, Ip4Port_t port,
                                                       bool isUserPort) {

  const auto basePart = getDomainPortBase(domainId);
  ParticipantId_t participantPart = port - basePart;

  uint16_t offset = 0;
  if (isUserPort) {
    offset = D3;
  } else {
    offset = D1;
  }

  participantPart -= offset;

  auto id = static_cast<ParticipantId_t>(participantPart / PG);
  if (id * PG + basePart + offset == port) {
    return id;
  } else {
    return PARTICIPANT_ID_INVALID;
  }
}

} // namespace rtps

#endif // RTPS_UDP_H
