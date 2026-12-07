#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "rtps/common/types.hpp"

namespace rtps {

/// The GUID-prefix incarnation (bytes 10-11, see Domain::guidIncarnation())
/// last used by each (domain id, participant id), for memory that survives a
/// software reset: ESP targets keep one in RTC memory (or .noinit RAM), so a
/// rebooted board disposes, per participant, the identity peers may still
/// hold. Keyed by both ids because the rest of the prefix is: two
/// participants on different domains, or on one domain with different ids,
/// have different prefixes and so different previous incarnations.
///
/// A plain aggregate with no constructor, so it can live in uninitialized
/// memory: after a power-on its contents are arbitrary, and validate() tells
/// that apart (the magic, then a per-slot check word that a cleared slot can
/// never pass). Not thread-safe; the owner serializes access.
struct IncarnationTable {
  /// 'RTP2'. The single-record layout before it used 'RTPI', so a board
  /// updated across the change starts from an empty table.
  static constexpr uint32_t kMagic = 0x52545032;
  static constexpr std::size_t kSlots = 8;

  struct Slot {
    uint8_t domain;
    uint8_t participant;
    uint16_t incarnation;
    uint16_t check;   // checkFor(domain, participant, incarnation) when in use
    uint16_t written; // `clock` when last stored: a full table replaces the oldest
  };

  uint32_t magic;
  uint16_t clock; // counts store()s (wrapping); see Slot::written
  uint16_t reserved;
  Slot slots[kSlots];

  /// Clears the table unless it holds what a previous boot stored.
  void validate() {
    if (magic != kMagic) {
      clear();
    }
  }

  void clear() {
    magic = kMagic;
    clock = 0;
    reserved = 0;
    std::fill(std::begin(slots), std::end(slots), Slot{0, 0, 0, 0, 0});
  }

  /// The incarnation last stored for this domain and participant id.
  std::optional<uint16_t> lookup(DomainId_t domain, ParticipantId_t participant) const {
    const auto id = static_cast<uint8_t>(participant);
    const auto *slot = std::find_if(std::begin(slots), std::end(slots),
                                    [&](const Slot &s) { return isFor(s, domain, id); });
    if (slot == std::end(slots)) {
      return std::nullopt;
    }
    return slot->incarnation;
  }

  /// Whether any participant id of this domain last used `incarnation`.
  bool holds(DomainId_t domain, uint16_t incarnation) const {
    return std::any_of(std::begin(slots), std::end(slots), [&](const Slot &slot) {
      return slot.domain == domain && slot.incarnation == incarnation && inUse(slot);
    });
  }

  /// Records `incarnation` for this domain and participant id: in its own
  /// slot, else a free one, else the one least recently stored to (an update
  /// counts as a store, so a participant that just recorded a new identity
  /// keeps it over one not heard of since). Ages are taken modulo the 16-bit
  /// clock, so its wrap does not matter.
  void store(DomainId_t domain, ParticipantId_t participant, uint16_t incarnation) {
    const auto id = static_cast<uint8_t>(participant);
    auto *target = std::find_if(std::begin(slots), std::end(slots),
                                [&](const Slot &s) { return isFor(s, domain, id); });
    if (target == std::end(slots)) {
      target = std::find_if(std::begin(slots), std::end(slots),
                            [](const Slot &slot) { return !inUse(slot); });
    }
    if (target == std::end(slots)) {
      // The oldest; on a tie, the first.
      target = std::max_element(std::begin(slots), std::end(slots),
                                [this](const Slot &a, const Slot &b) { return age(a) < age(b); });
    }
    ++clock;
    *target = Slot{domain, id, incarnation, checkFor(domain, id, incarnation), clock};
  }

private:
  uint16_t age(const Slot &slot) const { return static_cast<uint16_t>(clock - slot.written); }
  // A cleared slot (all zero) passes only for a key of 0xFFFF, i.e. domain
  // 255, which no Domain runs on (MAX_DOMAIN_ID).
  static uint16_t checkFor(uint8_t domain, uint8_t participant, uint16_t incarnation) {
    const auto key = static_cast<uint16_t>((domain << 8) | participant);
    return static_cast<uint16_t>(~(incarnation ^ key));
  }
  static bool inUse(const Slot &slot) {
    return slot.check == checkFor(slot.domain, slot.participant, slot.incarnation);
  }
  static bool isFor(const Slot &slot, uint8_t domain, uint8_t participant) {
    return slot.domain == domain && slot.participant == participant && inUse(slot);
  }
};

} // namespace rtps
