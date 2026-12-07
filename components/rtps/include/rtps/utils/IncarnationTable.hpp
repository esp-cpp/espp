#pragma once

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
    uint16_t check; // checkFor(domain, participant, incarnation) when in use
    uint16_t reserved;
  };

  uint32_t magic;
  uint8_t next; // the slot a store() overwrites when every slot is in use
  uint8_t reserved[3];
  Slot slots[kSlots];

  /// Clears the table unless it holds what a previous boot stored.
  void validate() {
    if (magic != kMagic || next >= kSlots) {
      clear();
    }
  }

  void clear() {
    magic = kMagic;
    next = 0;
    for (auto &slot : slots) {
      slot = Slot{0, 0, 0, 0, 0};
    }
  }

  /// The incarnation last stored for this domain and participant id.
  std::optional<uint16_t> lookup(DomainId_t domain, ParticipantId_t participant) const {
    const auto id = static_cast<uint8_t>(participant);
    for (const auto &slot : slots) {
      if (isFor(slot, domain, id)) {
        return slot.incarnation;
      }
    }
    return std::nullopt;
  }

  /// Whether any participant id of this domain last used `incarnation`.
  bool holds(DomainId_t domain, uint16_t incarnation) const {
    for (const auto &slot : slots) {
      if (slot.domain == domain && slot.incarnation == incarnation && inUse(slot)) {
        return true;
      }
    }
    return false;
  }

  /// Records `incarnation` for this domain and participant id: in its own
  /// slot, else a free one, else the oldest-written one in turn.
  void store(DomainId_t domain, ParticipantId_t participant, uint16_t incarnation) {
    const auto id = static_cast<uint8_t>(participant);
    Slot *target = nullptr;
    for (auto &slot : slots) {
      if (isFor(slot, domain, id)) {
        target = &slot;
        break;
      }
    }
    if (target == nullptr) {
      for (auto &slot : slots) {
        if (!inUse(slot)) {
          target = &slot;
          break;
        }
      }
    }
    if (target == nullptr) {
      target = &slots[next];
      next = static_cast<uint8_t>((next + 1) % kSlots);
    }
    *target = Slot{domain, id, incarnation, checkFor(domain, id, incarnation), 0};
  }

private:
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
