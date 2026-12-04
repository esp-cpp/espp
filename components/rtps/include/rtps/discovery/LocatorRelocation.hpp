/*
The MIT License
Copyright (c) 2026 ATDev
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
THE SOFTWARE.
*/

#ifndef RTPS_LOCATORRELOCATION_H
#define RTPS_LOCATORRELOCATION_H

#include "rtps/common/Locator.hpp"
#include "rtps/common/types.hpp"
#include "rtps/config.hpp"

#include <array>
#include <cstdint>

namespace rtps {

/// The same locator: kind, address and port.
inline bool isSameLocator(const LocatorIPv4 &a, const LocatorIPv4 &b) {
  return a.kind == b.kind && a.address == b.address && a.port == b.port;
}

/// Where a known remote participant's traffic goes after it announced other
/// unicast locators under the same GUID prefix (its address changed - a DHCP
/// client given another lease - and it replaced its announcement in place,
/// RTPS 2.5 8.5.3.1). Built by Participant::relocateRemoteParticipant() from
/// the locators it held and the ones just announced, and applied to every
/// proxy of that participant and to the SEDP registry's records of its
/// endpoints, so nothing has to be forgotten and rediscovered (no unmatch, no
/// gap in user traffic).
struct LocatorRelocation {
  /// Unicast addresses the participant announced before and no longer does.
  std::array<Ip4AddressBytes, 2 * Config::SPDP_MAX_NUM_LOCATORS> gone{};
  uint8_t numGone = 0;
  /// The metatraffic unicast locator now chosen for it (as on discovery:
  /// one on our subnet first), for the proxies of its builtin endpoints.
  LocatorIPv4 metatraffic;
  /// The address of the default unicast locator now chosen for it, for its
  /// user endpoints' locators that named a gone address (their port is kept:
  /// an endpoint may have a port of its own).
  Ip4AddressBytes userAddress{};
  bool hasUserAddress = false;

  bool isGone(const Ip4AddressBytes &address) const {
    for (uint8_t i = 0; i < numGone; ++i) {
      if (gone[i] == address) {
        return true;
      }
    }
    return false;
  }

  /// Moves `locator`, the one a proxy of the participant's endpoint
  /// `remoteEntity` sends to, if it has to. Returns true when it changed.
  bool apply(LocatorIPv4 &locator, const EntityId_t &remoteEntity) const {
    if (!locator.isValid()) {
      return false;
    }
    const bool builtin =
        (static_cast<uint8_t>(remoteEntity.entityKind) & 0xC0) == 0xC0; // RTPS 2.5 9.3.1.2
    if (builtin) {
      if (!metatraffic.isValid() || isSameLocator(locator, metatraffic)) {
        return false;
      }
      locator = metatraffic;
      return true;
    }
    if (!hasUserAddress || !isGone(locator.address) || locator.address == userAddress) {
      return false;
    }
    locator.address = userAddress;
    return true;
  }
};

} // namespace rtps

#endif // RTPS_LOCATORRELOCATION_H
