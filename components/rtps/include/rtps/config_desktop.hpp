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

#ifndef RTPS_CONFIG_DESKTOP_H
#define RTPS_CONFIG_DESKTOP_H

#include "rtps/common/types.hpp"

namespace rtps {

#define IS_LITTLE_ENDIAN 1

// NOTE: this header sets capacity LIMITS only. The storage POLICY (static
// std::array vs heap-backed growable std::deque) is orthogonal and controlled
// centrally by RTPS_STORAGE_DYNAMIC, selected in config.hpp: dynamic by default
// on host/PC builds, explicit opt-in on ESP (Kconfig, default static). Selecting
// this profile therefore does NOT by itself switch storage to dynamic - which
// matters on ESP, where a relaxed limits profile must not silently enable heap
// storage. See storages/StorageArray.hpp. Capacity only - never touches wire bytes.

namespace Config {
// ---------------------------------------------------------------------------
// Overridable settings: every constant below with an RTPS_CFG_<NAME> default
// block can be changed individually WITHOUT switching profiles by defining
// that macro as a compile definition before this header is included - e.g.
// -DRTPS_CFG_NUM_STATELESS_WRITERS=16. They fall in four groups:
//  - capacity caps (pool / history / name-length sizes; capacity only),
//  - discovery and reliability timing (announcement, heartbeat, leases: WHEN
//    messages are sent, never what is sent),
//  - task scheduling (priorities and stacks of the engine's tasks),
//  - the domain id, which selects the UDP port base and GUID prefix byte 9.
// None changes the wire format. On ESP-IDF the Kconfig menus under "RTPS"
// (Custom capacity overrides, Discovery and reliability timing, Tasks, Domain
// id) wire these up (0 = keep the profile default, except the domain id); on
// host builds pass RTPS_LIMIT_OVERRIDES to espp.cmake. The overrides MUST be
// applied when compiling the rtps sources themselves (the pools are sized in
// the library), which both mechanisms guarantee; defining them for only a
// consumer translation unit would silently disagree with the library.
// ---------------------------------------------------------------------------

// Wire identity, never a knob: goes into every RTPS message header, our SPDP
// announcement and GUID prefix bytes 7-8 (Domain::generateGuidPrefix).
const VendorId_t VENDOR_ID = {13, 37};
// GUID_RANDOM: derive each participant prefix from OS entropy (see
// Domain::generateGuidPrefix). A fixed prefix here makes every desktop
// participant share an identity, which breaks discovery between them.
const GuidPrefix_t BASE_GUID_PREFIX = GUID_RANDOM;

// ---------------------------------------------------------------------------
// "host" limits profile (DEFAULT for non-ESP builds).
//
// RELAXED, fully-static capacity caps suitable for a compute host (laptop /
// Jetson / server) out-of-the-box. This is NOT a tiny profile: it is sized for
// real (small-to-medium) DDS graphs while keeping the deterministic,
// compile-time-static allocation model. For very large graphs select the
// "host_large" profile (config_host_large.hpp) via RTPS_LIMITS_PROFILE.
//
// NOTE: these are pure capacity caps and do NOT affect any bytes on the wire.
// ---------------------------------------------------------------------------
// Default DDS domain id (the ROS_DOMAIN_ID equivalent; 0..232 with UDP): the id
// of every participant that leaves RtpsParticipant::Config::domain_id unset.
// The port base (7400 + 250 * id) and GUID prefix byte 9 derive from it, so
// every participant on a domain must use the same value. On ESP-IDF:
// menuconfig RTPS -> Domain id.
#ifndef RTPS_CFG_DOMAIN_ID
#define RTPS_CFG_DOMAIN_ID 0
#endif
const uint8_t DOMAIN_ID = RTPS_CFG_DOMAIN_ID;

// Reassembly / large-sample cap (bytes). A sample larger than this is refused on
// publish and any partial reassembly exceeding it is dropped. On host this is the
// growable (Slice B deque) upper bound. Kept in sync with the facade's
// max_payload_size via the RTPS_MAX_SAMPLE_SIZE build macro when fragmentation is
// enabled. Capacity only - never touches wire bytes.
#ifndef RTPS_MAX_SAMPLE_SIZE
#define RTPS_MAX_SAMPLE_SIZE (8u * 1024u * 1024u) // 8 MB
#endif
const DataSize_t MAX_SAMPLE_SIZE = RTPS_MAX_SAMPLE_SIZE;

#ifndef RTPS_CFG_MAX_NUM_PARTICIPANTS
#define RTPS_CFG_MAX_NUM_PARTICIPANTS 8
#endif
const uint8_t MAX_NUM_PARTICIPANTS = RTPS_CFG_MAX_NUM_PARTICIPANTS;
#ifndef RTPS_CFG_NUM_STATELESS_WRITERS
#define RTPS_CFG_NUM_STATELESS_WRITERS 16
#endif
const uint8_t NUM_STATELESS_WRITERS = RTPS_CFG_NUM_STATELESS_WRITERS;
#ifndef RTPS_CFG_NUM_STATELESS_READERS
#define RTPS_CFG_NUM_STATELESS_READERS 16
#endif
const uint8_t NUM_STATELESS_READERS = RTPS_CFG_NUM_STATELESS_READERS;
#ifndef RTPS_CFG_NUM_STATEFUL_READERS
#define RTPS_CFG_NUM_STATEFUL_READERS 32
#endif
const uint8_t NUM_STATEFUL_READERS = RTPS_CFG_NUM_STATEFUL_READERS;
#ifndef RTPS_CFG_NUM_STATEFUL_WRITERS
#define RTPS_CFG_NUM_STATEFUL_WRITERS 32
#endif
const uint8_t NUM_STATEFUL_WRITERS = RTPS_CFG_NUM_STATEFUL_WRITERS;
#ifndef RTPS_CFG_NUM_WRITERS_PER_PARTICIPANT
#define RTPS_CFG_NUM_WRITERS_PER_PARTICIPANT 16
#endif
const uint8_t NUM_WRITERS_PER_PARTICIPANT = RTPS_CFG_NUM_WRITERS_PER_PARTICIPANT;
#ifndef RTPS_CFG_NUM_READERS_PER_PARTICIPANT
#define RTPS_CFG_NUM_READERS_PER_PARTICIPANT 16
#endif
const uint8_t NUM_READERS_PER_PARTICIPANT = RTPS_CFG_NUM_READERS_PER_PARTICIPANT;
#ifndef RTPS_CFG_NUM_WRITER_PROXIES_PER_READER
#define RTPS_CFG_NUM_WRITER_PROXIES_PER_READER 8
#endif
const uint8_t NUM_WRITER_PROXIES_PER_READER = RTPS_CFG_NUM_WRITER_PROXIES_PER_READER;
#ifndef RTPS_CFG_NUM_READER_PROXIES_PER_WRITER
#define RTPS_CFG_NUM_READER_PROXIES_PER_WRITER 8
#endif
const uint8_t NUM_READER_PROXIES_PER_WRITER = RTPS_CFG_NUM_READER_PROXIES_PER_WRITER;

// uint16_t (not uint8_t): these bound SEDP MemoryPool<> sizes and the host
// value (256) already exceeds the 255 uint8_t range; host_large goes higher
// still. MemoryPool<TYPE, uint32_t SIZE> widens the value, so uint16_t is safe.
// Remote user endpoints remembered from discovery, matched or not (the names
// predate that: the registry used to hold the unmatched ones only). A peer
// announces an endpoint once, so a local endpoint created later matches a
// remote one from here; size for every remote user writer / reader on the
// domain.
#ifndef RTPS_CFG_MAX_NUM_UNMATCHED_REMOTE_WRITERS
#define RTPS_CFG_MAX_NUM_UNMATCHED_REMOTE_WRITERS 256
#endif
const uint16_t MAX_NUM_UNMATCHED_REMOTE_WRITERS = RTPS_CFG_MAX_NUM_UNMATCHED_REMOTE_WRITERS;
#ifndef RTPS_CFG_MAX_NUM_UNMATCHED_REMOTE_READERS
#define RTPS_CFG_MAX_NUM_UNMATCHED_REMOTE_READERS 128
#endif
const uint16_t MAX_NUM_UNMATCHED_REMOTE_READERS = RTPS_CFG_MAX_NUM_UNMATCHED_REMOTE_READERS;

#ifndef RTPS_CFG_MAX_NUM_READER_CALLBACKS
#define RTPS_CFG_MAX_NUM_READER_CALLBACKS 8
#endif
const uint8_t MAX_NUM_READER_CALLBACKS = RTPS_CFG_MAX_NUM_READER_CALLBACKS;

#ifndef RTPS_CFG_HISTORY_SIZE_STATELESS
// 8 (was 2): with only 2 slots a saturated BEST_EFFORT publisher immediately
// overwrites unsent samples; the relaxed host profile can afford real slack.
#define RTPS_CFG_HISTORY_SIZE_STATELESS 8
#endif
const uint8_t HISTORY_SIZE_STATELESS = RTPS_CFG_HISTORY_SIZE_STATELESS;
#ifndef RTPS_CFG_HISTORY_SIZE_STATEFUL
#define RTPS_CFG_HISTORY_SIZE_STATEFUL 16
#endif
const uint8_t HISTORY_SIZE_STATEFUL = RTPS_CFG_HISTORY_SIZE_STATEFUL;

#ifndef RTPS_CFG_MAX_TYPENAME_LENGTH
#define RTPS_CFG_MAX_TYPENAME_LENGTH 64
#endif
const uint8_t MAX_TYPENAME_LENGTH = RTPS_CFG_MAX_TYPENAME_LENGTH;
#ifndef RTPS_CFG_MAX_TOPICNAME_LENGTH
#define RTPS_CFG_MAX_TOPICNAME_LENGTH 64
#endif
const uint8_t MAX_TOPICNAME_LENGTH = RTPS_CFG_MAX_TOPICNAME_LENGTH;

// Tasks (menuconfig RTPS -> Tasks). The engine runs exactly two kinds of task:
// the transport's worker pool + reactor (THREAD_POOL_READER_*) and the Domain's
// protocol task (SPDP_WRITER_*). Heartbeats and SPDP run on the protocol task,
// writers send inline, so there are no separate heartbeat/writer tasks to size.
// Stack of the transport's worker pool and reactor tasks (EsppTransport),
// which run every reader and matched callback. Applied on ESP only (espp::Task
// sets stacks through esp_pthread; a host std::thread uses the platform
// default). menuconfig RTPS -> Tasks.
// The 1600 is a host figure that nothing applies; selected ON the target (the
// Kconfig limits-profile choice puts this header on an ESP32 too) this IS the
// FreeRTOS stack of every receive worker, and 1600 overflows on the first
// datagram - so on ESP it is the embedded profile's 8192, as the capacity
// profiles are about pool sizes, not task stacks.
#ifndef RTPS_CFG_THREAD_POOL_READER_STACKSIZE
#if defined(ESP_PLATFORM)
#define RTPS_CFG_THREAD_POOL_READER_STACKSIZE 8192
#else
#define RTPS_CFG_THREAD_POOL_READER_STACKSIZE 1600
#endif
#endif
const int THREAD_POOL_READER_STACKSIZE = RTPS_CFG_THREAD_POOL_READER_STACKSIZE; // byte
// Stack requested for the protocol task (SPDP announcements, heartbeats,
// liveliness). Domain::initializeTransport() raises anything below 4096 to
// 4096 before creating the task, on every target. espp::Task applies the stack
// size only on ESP (esp_pthread), so there the task gets max(this, 4096); on a
// host build std::thread uses the platform default stack and this value (like
// THREAD_POOL_READER_STACKSIZE) has no effect. menuconfig RTPS -> Tasks.
#ifndef RTPS_CFG_SPDP_WRITER_STACKSIZE
#if defined(ESP_PLATFORM)
#define RTPS_CFG_SPDP_WRITER_STACKSIZE 4096 // see THREAD_POOL_READER_STACKSIZE above
#else
#define RTPS_CFG_SPDP_WRITER_STACKSIZE 550
#endif
#endif
const uint16_t SPDP_WRITER_STACKSIZE = RTPS_CFG_SPDP_WRITER_STACKSIZE; // byte

// Discovery / reliability timing (menuconfig RTPS -> Discovery and reliability
// timing). All change only WHEN messages are sent, never what is sent.
// Reliable (stateful) writers send a HEARTBEAT every SF_WRITER_HB_PERIOD_MS
// (a quarter of it while a remote reader has unacknowledged changes).
#ifndef RTPS_CFG_SF_WRITER_HB_PERIOD_MS
#define RTPS_CFG_SF_WRITER_HB_PERIOD_MS 2000
#endif
const uint16_t SF_WRITER_HB_PERIOD_MS = RTPS_CFG_SF_WRITER_HB_PERIOD_MS;
// A reliable reader that is missing samples answers a writer's HEARTBEATs with
// an ACKNACK at most once per SFR_ACKNACK_MIN_INTERVAL_MS (and one it misses
// nothing for not at all when its FinalFlag is set). Fast DDS and Cyclone DDS
// coalesce their responses the same way; answering every HEARTBEAT at once
// let a reader that fell behind a 20 Hz writer spiral: each stale HEARTBEAT it
// worked through got an ACKNACK, each ACKNACK a GAP + HEARTBEAT back, and
// the backlog grew faster than it drained (the QEMU soak).
#ifndef RTPS_CFG_SFR_ACKNACK_MIN_INTERVAL_MS
#define RTPS_CFG_SFR_ACKNACK_MIN_INTERVAL_MS 100
#endif
const uint16_t SFR_ACKNACK_MIN_INTERVAL_MS = RTPS_CFG_SFR_ACKNACK_MIN_INTERVAL_MS;
// Every participant announces itself (SPDP) every SPDP_RESEND_PERIOD_MS.
#ifndef RTPS_CFG_SPDP_RESEND_PERIOD_MS
#define RTPS_CFG_SPDP_RESEND_PERIOD_MS 1000
#endif
const uint16_t SPDP_RESEND_PERIOD_MS = RTPS_CFG_SPDP_RESEND_PERIOD_MS;
// Remote liveliness is checked every (SPDP_CYCLECOUNT_HEARTBEAT + 1) announce
// rounds, i.e. every (SPDP_CYCLECOUNT_HEARTBEAT + 1) * SPDP_RESEND_PERIOD_MS.
#ifndef RTPS_CFG_SPDP_CYCLECOUNT_HEARTBEAT
#define RTPS_CFG_SPDP_CYCLECOUNT_HEARTBEAT 2
#endif
const uint8_t SPDP_CYCLECOUNT_HEARTBEAT = RTPS_CFG_SPDP_CYCLECOUNT_HEARTBEAT;
// Priority of the protocol task (see SPDP_WRITER_STACKSIZE). menuconfig RTPS -> Tasks.
#ifndef RTPS_CFG_SPDP_WRITER_PRIO
#define RTPS_CFG_SPDP_WRITER_PRIO 3
#endif
const uint8_t SPDP_WRITER_PRIO = RTPS_CFG_SPDP_WRITER_PRIO;
// Remote participants tracked at once (the SPDP proxy pool). uint16_t here, like
// the unmatched-remote registries: a host may sit on a domain with hundreds of
// participants. The embedded profile keeps uint8_t.
#ifndef RTPS_CFG_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS
#define RTPS_CFG_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS 32
#endif
const uint16_t SPDP_MAX_NUMBER_FOUND_PARTICIPANTS = RTPS_CFG_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS;
// Locators kept per list (metatraffic/default x unicast/multicast: 4 lists) of
// every remote participant proxy, so each slot of
// SPDP_MAX_NUMBER_FOUND_PARTICIPANTS grows by 4 x 12 bytes per locator. A peer
// announcing more keeps the first ones, with one on our network preferred.
#ifndef RTPS_CFG_SPDP_MAX_NUM_LOCATORS
#define RTPS_CFG_SPDP_MAX_NUM_LOCATORS 8
#endif
const uint8_t SPDP_MAX_NUM_LOCATORS = RTPS_CFG_SPDP_MAX_NUM_LOCATORS;
// Lease (seconds) this participant announces for itself, and the lease assumed
// for a remote participant that announces none (usually overwritten by remote
// info). Must comfortably exceed SPDP_RESEND_PERIOD_MS: a peer drops us when it
// misses announcements for a whole lease.
#ifndef RTPS_CFG_SPDP_DEFAULT_REMOTE_LEASE_DURATION_S
#define RTPS_CFG_SPDP_DEFAULT_REMOTE_LEASE_DURATION_S 100
#endif
const Duration_t SPDP_DEFAULT_REMOTE_LEASE_DURATION = {
    RTPS_CFG_SPDP_DEFAULT_REMOTE_LEASE_DURATION_S, 0};
// Absolute maximum lease (seconds) honoured for a remote participant, whatever
// it announces: a silent peer is dropped after min(its lease, this).
#ifndef RTPS_CFG_SPDP_MAX_REMOTE_LEASE_DURATION_S
#define RTPS_CFG_SPDP_MAX_REMOTE_LEASE_DURATION_S 180
#endif
const Duration_t SPDP_MAX_REMOTE_LEASE_DURATION = {RTPS_CFG_SPDP_MAX_REMOTE_LEASE_DURATION_S, 0};
// When the remote-participant pool is full - or the builtin discovery
// endpoints' proxy pools, which a new participant needs a slot in too - and
// yet another participant announces itself, forget one this participant has
// no use for (none of its
// endpoints matched by any user endpoint of ours) so the newcomer gets the
// slot: oldest discovered first, never one discovered less than
// SPDP_EVICT_MIN_AGE_MS ago (its endpoint discovery may still be in flight),
// at most one per SPDP_RESEND_PERIOD_MS for a peer evicted before and one for a
// peer never evicted (two budgets, see SPDP_EVICT_READMIT_HOLDOFF_MS), and an
// expired participant before any live one. Each eviction is logged: a domain that keeps evicting
// wants a bigger SPDP_MAX_NUMBER_FOUND_PARTICIPANTS. menuconfig RTPS -> Discovery timing.
#ifndef RTPS_CFG_SPDP_EVICT_UNUSED_PARTICIPANTS
#define RTPS_CFG_SPDP_EVICT_UNUSED_PARTICIPANTS 1
#endif
const bool SPDP_EVICT_UNUSED_PARTICIPANTS = RTPS_CFG_SPDP_EVICT_UNUSED_PARTICIPANTS != 0;
#ifndef RTPS_CFG_SPDP_EVICT_MIN_AGE_MS
#define RTPS_CFG_SPDP_EVICT_MIN_AGE_MS (3 * RTPS_CFG_SPDP_RESEND_PERIOD_MS)
#endif
const uint32_t SPDP_EVICT_MIN_AGE_MS = RTPS_CFG_SPDP_EVICT_MIN_AGE_MS;
// A participant this one evicted is not let back in by evicting another one
// for this long after (it still takes a free slot at once). Without it, on a
// domain that stays bigger than the pool, the rejected peers re-announce every
// period and take turns displacing each other at the eviction rate, and a peer
// never seen before - the one this participant may actually need - competes
// with all of them for the one slot per period and can lose every round. Held
// off, the just-evicted go to the back of the queue, and the one eviction per
// period is budgeted per kind - former evictees and never-evicted peers each
// have their own - so a stream of fresh GUIDs cannot starve a peer evicted
// earlier that is needed now, nor the other way round; the churn is at most
// two per period. menuconfig RTPS -> Discovery timing.
#ifndef RTPS_CFG_SPDP_EVICT_READMIT_HOLDOFF_MS
#define RTPS_CFG_SPDP_EVICT_READMIT_HOLDOFF_MS (5 * RTPS_CFG_SPDP_RESEND_PERIOD_MS)
#endif
const uint32_t SPDP_EVICT_READMIT_HOLDOFF_MS = RTPS_CFG_SPDP_EVICT_READMIT_HOLDOFF_MS;

// Transport channel pool: 2 shared multicast channels (SPDP metatraffic +
// user multicast) + 2 unicast channels per participant (builtin + user), plus
// any dedicated endpoint ports (max_prioritized_endpoint_ports, default 4)
// drawn at runtime. Sized so the profile's MAX_NUM_PARTICIPANTS budget fits
// with dedicated-port headroom; cross-checked at build time.
#ifndef RTPS_CFG_MAX_NUM_UDP_CONNECTIONS
#define RTPS_CFG_MAX_NUM_UDP_CONNECTIONS 24
#endif
const int MAX_NUM_UDP_CONNECTIONS = RTPS_CFG_MAX_NUM_UDP_CONNECTIONS;

// Priority of the transport's worker pool and reactor tasks (EsppTransport);
// the pool depth is fixed in the transport. menuconfig RTPS -> Tasks.
#ifndef RTPS_CFG_THREAD_POOL_READER_PRIO
#define RTPS_CFG_THREAD_POOL_READER_PRIO 3
#endif
const int THREAD_POOL_READER_PRIO = RTPS_CFG_THREAD_POOL_READER_PRIO;
} // namespace Config
} // namespace rtps

#endif // RTPS_CONFIG_DESKTOP_H
