// The reset-surviving table of GUID-prefix incarnations (IncarnationTable).
//
// ESP targets keep the incarnation (GUID prefix bytes 10-11) each
// participant last used in RTC memory, so a rebooted board disposes the
// identity peers may still hold. It used to be one record for every Domain:
// with participants on two domains - both on participant id 0, their port
// blocks differ - each disposed the OTHER's incarnation after a reboot, a
// GUID that never existed, and peers kept the real ones until their lease
// ran out. The table is keyed by domain id and participant id. The table is
// plain code, so the host checks it here; Domain.cpp uses it on ESP only.
//
// Exits 0 on success, 1 on the first failed check.

#include <cstdio>
#include <cstring>

#include "rtps/utils/IncarnationTable.hpp"

namespace {

#define CHECK(cond, msg)                                                                           \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL: %s (line %d)\n", msg, __LINE__);                                          \
      return false;                                                                                \
    }                                                                                              \
  } while (0)

using rtps::IncarnationTable;

bool is(const std::optional<uint16_t> &got, uint16_t want) {
  return got.has_value() && *got == want;
}

bool run_checks() {
  IncarnationTable table;

  std::printf("power-on: arbitrary contents read as empty\n");
  for (const int fill : {0x00, 0xA5, 0xFF}) {
    std::memset(&table, fill, sizeof(table));
    table.validate();
    CHECK(table.magic == IncarnationTable::kMagic, "validate() cleared the table");
    CHECK(!table.lookup(0, 0).has_value(), "a cleared slot matches no domain 0 / id 0");
    CHECK(!table.lookup(42, 0).has_value(), "nothing is recorded");
  }

  std::printf("the old single-record layout ('RTPI') reads as empty\n");
  std::memset(&table, 0, sizeof(table));
  table.magic = 0x52545049;
  table.validate();
  CHECK(table.magic == IncarnationTable::kMagic && !table.lookup(0, 0).has_value(),
        "an old record is not read as a slot");

  std::printf("two domains, one participant id: two slots\n");
  table.store(42, 0, 0x1234);
  table.store(43, 0, 0x5678);
  CHECK(is(table.lookup(42, 0), 0x1234), "domain 42's incarnation");
  CHECK(is(table.lookup(43, 0), 0x5678), "domain 43's incarnation (the bug: 42's was overwritten)");
  CHECK(!table.lookup(42, 1).has_value(), "the same domain with another id is another key");
  // What a Domain's first participant checks its fresh incarnation against:
  // every id's on its domain, not only its own.
  CHECK(table.holds(42, 0x1234) && table.holds(43, 0x5678), "holds() finds each domain's");
  CHECK(!table.holds(42, 0x5678), "but not another domain's");
  CHECK(!table.holds(0, 0), "nor a cleared slot's zeros");

  std::printf("a software reset keeps it\n");
  IncarnationTable after_reset;
  std::memcpy(&after_reset, &table, sizeof(table));
  after_reset.validate();
  CHECK(is(after_reset.lookup(42, 0), 0x1234) && is(after_reset.lookup(43, 0), 0x5678),
        "both survive validate()");

  std::printf("storing again replaces the key's slot\n");
  table.store(42, 0, 0x9abc);
  CHECK(is(table.lookup(42, 0), 0x9abc), "domain 42's new incarnation");
  CHECK(is(table.lookup(43, 0), 0x5678), "domain 43's is untouched");

  std::printf("a slot with a damaged check word reads as empty\n");
  for (auto &slot : table.slots) {
    if (slot.domain == 43) {
      slot.incarnation ^= 0x0100;
    }
  }
  CHECK(!table.lookup(43, 0).has_value(), "the damaged slot is ignored");

  std::printf("full: the least recently stored slot goes, in turn\n");
  table.clear();
  for (uint8_t n = 0; n < IncarnationTable::kSlots; ++n) {
    table.store(10, static_cast<rtps::ParticipantId_t>(n), static_cast<uint16_t>(0x100 + n));
  }
  for (uint8_t n = 0; n < IncarnationTable::kSlots; ++n) {
    CHECK(is(table.lookup(10, static_cast<rtps::ParticipantId_t>(n)), 0x100 + n), "every key kept");
  }
  table.store(11, 0, 0x0aaa);
  CHECK(is(table.lookup(11, 0), 0x0aaa), "the new key was stored");
  CHECK(!table.lookup(10, 0).has_value(), "the first-written key made room");
  CHECK(is(table.lookup(10, 1), 0x101), "the second is kept");
  table.store(11, 1, 0x0bbb);
  CHECK(!table.lookup(10, 1).has_value(), "then the second made room");
  CHECK(is(table.lookup(11, 0), 0x0aaa) && is(table.lookup(11, 1), 0x0bbb), "both new keys kept");

  std::printf("an update counts as a store: the least recently stored key goes\n");
  for (const uint16_t start : {uint16_t{0}, uint16_t{0xfffc}}) { // the second wraps the clock
    table.clear();
    table.clock = start;
    for (uint8_t n = 0; n < IncarnationTable::kSlots; ++n) {
      table.store(10, static_cast<rtps::ParticipantId_t>(n), static_cast<uint16_t>(0x100 + n));
    }
    table.store(10, 0, 0x0ccc); // key 0 takes a new identity: now the newest
    table.store(11, 0, 0x0ddd);
    CHECK(is(table.lookup(10, 0), 0x0ccc), "the just-updated key is kept");
    CHECK(!table.lookup(10, 1).has_value(), "the least recently stored key made room");
    for (uint8_t n = 2; n < IncarnationTable::kSlots; ++n) {
      CHECK(is(table.lookup(10, static_cast<rtps::ParticipantId_t>(n)), 0x100 + n),
            "the others are kept");
    }
    CHECK(is(table.lookup(11, 0), 0x0ddd), "the new key was stored");
  }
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
