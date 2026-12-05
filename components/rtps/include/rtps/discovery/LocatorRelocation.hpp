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

#include <algorithm>
#include <array>
#include <cstdint>

namespace rtps {

/// Domain::changeLocalAddress(): one of our endpoints' own unicast locator
/// moves to the new address, keeping its port; a multicast or invalid one is
/// left alone.
inline void moveOwnLocator(FullLengthLocator &locator, const Ip4AddressBytes &address) {
  if (locator.kind != LocatorKind_t::LOCATOR_KIND_UDPv4 ||
      LocatorIPv4(locator).isMulticastAddress()) {
    return;
  }
  for (std::size_t i = 0; i < address.size(); ++i) {
    locator.address[12 + i] = address[i];
  }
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
  /// The default unicast locator chosen for it before and now (as on
  /// discovery). A user endpoint's locator that was the previous one - an
  /// endpoint that announced none uses its participant's default (Cyclone
  /// DDS) - becomes the new one, port included.
  LocatorIPv4 previousDefault;
  LocatorIPv4 newDefault;
  /// The address user endpoints' other locators that named a gone address
  /// move to: the new default's (or, without one, the metatraffic locator's).
  /// Their port is kept: an endpoint may have a port of its own.
  Ip4AddressBytes userAddress{};
  bool hasUserAddress = false;

  bool isGone(const Ip4AddressBytes &address) const {
    return std::any_of(gone.begin(), gone.begin() + numGone,
                       [&address](const Ip4AddressBytes &g) { return g == address; });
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
    if (previousDefault.isValid() && newDefault.isValid() &&
        isSameLocator(locator, previousDefault)) {
      if (isSameLocator(locator, newDefault)) {
        return false;
      }
      // It was using the participant's default: an endpoint that announced no
      // locator (Cyclone DDS), or one that announced the default itself (Fast
      // DDS, and this engine: the endpoint's locator IS the participant's
      // default socket). Either way it follows the default, port included.
      // Not told apart on purpose: an announced locator equal to the default
      // is the same socket, so keeping its old port would leave a Fast DDS
      // endpoint behind when its participant's default port changed.
      locator = newDefault;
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
