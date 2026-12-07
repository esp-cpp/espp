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

#ifndef RTPS_PARTICIPANT_H
#define RTPS_PARTICIPANT_H

#include "base_component.hpp"
#include "rtps/common/types.hpp"
#include "rtps/config.hpp"
#include "rtps/discovery/RecentEvictions.hpp"
#include "rtps/discovery/SEDPAgent.hpp"
#include "rtps/discovery/SPDPAgent.hpp"
#include "rtps/entities/ReaderRef.hpp"
#include "rtps/messages/MessageReceiver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>

namespace rtps {

class Writer;
class Reader;

class Participant : public espp::BaseComponent {
public:
  GuidPrefix_t m_guidPrefix;
  ParticipantId_t m_participantId;
  /// The GUID prefix this participant had in the previous boot, when the
  /// Domain could tell (ESP targets keep the prefix's incarnation bytes
  /// across a software reset: Domain::generateGuidPrefix). The SPDP agent
  /// disposes it before the first announcement, so peers forget the old
  /// incarnation at once instead of when its lease runs out.
  bool m_hasPreviousIncarnation = false;
  GuidPrefix_t m_previousIncarnationPrefix{};
  Ip4AddressBytes m_localIpAddress{{0, 0, 0, 0}};
  /// The DDS domain id of the Domain that owns this participant (set by
  /// reuse(), with the prefix, id and address); every locator it announces is
  /// on this domain's ports.
  DomainId_t m_domainId{Config::DOMAIN_ID};
  /// Prefix length (CIDR bits) of the local network, used to tell which of a
  /// peer's announced unicast locators is reachable (see
  /// Locator.hpp isSameSubnetAddress()).
  uint8_t m_localPrefixLength{DEFAULT_SUBNET_PREFIX_LENGTH};

  Participant();
  explicit Participant(const GuidPrefix_t &guidPrefix, ParticipantId_t participantId);

  // Not allowed because the message receiver contains a pointer to the
  // participant
  Participant(const Participant &) = delete;
  Participant(Participant &&) = delete;
  Participant &operator=(const Participant &) = delete;
  Participant &operator=(Participant &&) = delete;

  ~Participant();
  bool isValid();

  void reuse(const GuidPrefix_t &guidPrefix, ParticipantId_t participantId, DomainId_t domainId,
             const Ip4AddressBytes &localIpAddress,
             uint8_t localPrefixLength = DEFAULT_SUBNET_PREFIX_LENGTH);

  std::array<uint8_t, 3> getNextUserEntityKey();

  // Actually the only two function that should be used by the user
  bool registerOnNewPublisherMatchedCallback(void (*callback)(void *arg), void *args);
  bool registerOnNewSubscriberMatchedCallback(void (*callback)(void *arg), void *args);

  //! Not-thread-safe function to add a writer
  Writer *addWriter(Writer *writer);
  bool isWritersFull();
  bool deleteWriter(Writer *writer);

  //! Not-thread-safe function to add a reader
  Reader *addReader(Reader *reader);
  bool isReadersFull();
  bool deleteReader(Reader *reader);

  //! (Probably) Thread safe if writers cannot be removed
  Writer *getWriter(EntityId_t id);
  //! Lookup variant for the receive path: also captures the endpoint's pooled
  //! slot generation while m_mutex is held (i.e. atomically with the slot
  //! still being registered). Dispatch through the endpoint's *IfCurrent
  //! wrapper with this generation then rejects the delivery if the endpoint
  //! was deleted - and its slot possibly reused - after the lookup.
  Writer *getWriter(EntityId_t id, uint32_t &generation_out);
  Writer *getMatchingWriter(const TopicData &topicData);
  Writer *getMatchingWriter(const TopicDataCompressed &topicData);
  //! Every local writer a remote reader with this topic data can be matched
  //! to (topic, type and reliability compatible). Several local writers may
  //! share a topic; the remote reader gets a proxy on each. Fills `out`,
  //! returns the count. Takes m_mutex only for the walk.
  using Writers = std::array<Writer *, Config::NUM_WRITERS_PER_PARTICIPANT>;
  std::size_t getMatchingWriters(const TopicData &topicData, Writers &out);
  std::size_t getMatchingWriters(const TopicDataCompressed &topicData, Writers &out);

  //! (Probably) Thread safe if readers cannot be removed
  Reader *getReader(EntityId_t id);
  //! See getWriter(id, generation_out).
  Reader *getReader(EntityId_t id, uint32_t &generation_out);
  Reader *getReaderByWriterId(const Guid_t &guid);
  //! See getWriter(id, generation_out).
  Reader *getReaderByWriterId(const Guid_t &guid, uint32_t &generation_out);
  //! Every local reader matched to the remote writer `guid`, each with its
  //! slot generation captured under m_mutex (see getWriter(id,
  //! generation_out)). A submessage that leaves the reader unnamed (readerId
  //! ENTITYID_UNKNOWN: multicast, or a writer sending to several readers at
  //! once) is for all of them; getReaderByWriterId() finds only the first.
  using ReaderRef = rtps::ReaderRef;   // see rtps/entities/ReaderRef.hpp
  using ReaderRefs = rtps::ReaderRefs; // (shared with the MessageReceiver)
  std::size_t getReadersByWriterId(const Guid_t &guid, ReaderRefs &out);
  Reader *getMatchingReader(const TopicData &topicData);
  Reader *getMatchingReader(const TopicDataCompressed &topicData);
  //! Every local reader a remote writer with this topic data can be matched
  //! to; see getMatchingWriters().
  using Readers = std::array<Reader *, Config::NUM_READERS_PER_PARTICIPANT>;
  std::size_t getMatchingReaders(const TopicData &topicData, Readers &out);
  std::size_t getMatchingReaders(const TopicDataCompressed &topicData, Readers &out);

  bool addNewRemoteParticipant(const ParticipantProxyData &remotePart);
  bool removeRemoteParticipant(const GuidPrefix_t &prefix);
  void removeAllProxiesOfParticipant(const GuidPrefix_t &prefix);
  /// Removes the remote endpoint `guid` from the proxies of every local
  /// endpoint. Returns true if any local endpoint held a proxy for it, i.e. a
  /// proxy slot came free.
  bool removeProxyFromAllEndpoints(const Guid_t &guid);

  const ParticipantProxyData *findRemoteParticipant(const GuidPrefix_t &prefix);
  /// A copy of what we hold for the remote participant `prefix`, taken under
  /// the participant mutex (safe while discovery runs, unlike reading through
  /// findRemoteParticipant()'s pointer). False when it is not known.
  bool copyRemoteParticipant(const GuidPrefix_t &prefix, ParticipantProxyData &out);
  void refreshRemoteParticipantLiveliness(const GuidPrefix_t &prefix);
  /// What an SPDP announcement from `prefix`, numbered `sn`, means for the
  /// remote participant we may know by that prefix - decided and recorded in
  /// one step under the participant mutex (the lease sweep removes entries
  /// concurrently).
  enum class AnnouncementVerdict : uint8_t {
    Unknown, ///< no such participant: discover it
    Known,   ///< a known participant; its lease and highest SPDP number were refreshed
    Restart, ///< a known participant restarted with this prefix (SPDPAgent::isRestart):
             ///< forget it and discover it afresh; nothing was refreshed
    Moved,   ///< a known participant announced other unicast locators in a newer
             ///< announcement (its address changed): relocateRemoteParticipant();
             ///< nothing was refreshed
  };
  /// `announced` is the announcement as parsed; without it a known
  /// participant is never Moved.
  AnnouncementVerdict
  noteRemoteParticipantAnnouncement(const GuidPrefix_t &prefix, const SequenceNumber_t &sn,
                                    const ParticipantProxyData *announced = nullptr);
  /// A known participant announced other unicast locators (Verdict::Moved):
  /// take them, and point every proxy of its endpoints - at our builtin and
  /// user endpoints - and the SEDP registry's records of them at the new
  /// address, without unmatching anything. Refreshes its lease and highest
  /// SPDP number as Verdict::Known does. Returns false when the participant
  /// is no longer known. Lock order as removeRemoteParticipant().
  bool relocateRemoteParticipant(const ParticipantProxyData &announced, const SequenceNumber_t &sn);
  /// Domain::changeLocalAddress() for this participant: take `prefix` and
  /// `address` / `prefixLength`, forget every remote participant, move every
  /// endpoint to the new identity (dropping the writers' histories) and
  /// announce the user endpoints again; the previous prefix is disposed by
  /// the SPDP agent on its next announce cycles. Called with the receive
  /// path gated off and the protocol loop held (see the Domain).
  void changeIdentity(const GuidPrefix_t &prefix, const Ip4AddressBytes &address,
                      uint8_t prefixLength);
  /// Points every local endpoint's proxy of the remote endpoint `guid` at
  /// `locator` (its SEDP re-announcement named another one). Returns how many moved.
  int relocateRemoteEndpoint(const Guid_t &guid, const LocatorIPv4 &locator);
  uint32_t getRemoteParticipantCount();
  MessageReceiver *getMessageReceiver();
  bool checkAndResetHeartbeats();
  //! With the remote-participant pool full - or the builtin discovery
  //! endpoints' proxy pools, which a newcomer needs a slot in as well - forget
  //! the participant we have the least use for so another can be added
  //! (Config::SPDP_EVICT_UNUSED_PARTICIPANTS):
  //! an expired one first, else the oldest-discovered one none of our user
  //! endpoints match, provided it is older than Config::SPDP_EVICT_MIN_AGE_MS.
  //! `newcomer` is the announcing participant the room is made for: one
  //! evicted less than Config::SPDP_EVICT_READMIT_HOLDOFF_MS ago gets nothing
  //! evicted for it; otherwise one eviction per SPDP_RESEND_PERIOD_MS (counted
  //! from a successful removal) from the budget of its kind - former evictees
  //! and never-evicted participants each have their own, so the churn is at
  //! most two per period and neither kind starves the other (see
  //! RecentEvictions). Returns
  //! true and sets `evicted` when a participant was removed; `reason` names the
  //! trigger in the warning. Callers hold the SPDP agent mutex (the documented
  //! order: SPDP agent -> SEDP agent -> Participant) and must not hold m_mutex.
  bool evictUnusedRemoteParticipant(const GuidPrefix_t &newcomer, GuidPrefix_t &evicted,
                                    const char *reason);

  bool hasReaderWithMulticastLocator(const std::array<uint8_t, 4> &address);

  void addBuiltInEndpoints(BuiltInEndpoints &endpoints);
  void newMessage(const uint8_t *data, DataSize_t size);

  SPDPAgent &getSPDPAgent();
  void printInfo();

private:
  friend class SizeInspector;
  MessageReceiver m_receiver;
  bool m_hasBuilInEndpoints = false;
  std::array<uint8_t, 3> m_nextUserEntityId{{0, 0, 1}};
  std::array<Writer *, Config::NUM_WRITERS_PER_PARTICIPANT> m_writers = {nullptr};
  std::array<Reader *, Config::NUM_READERS_PER_PARTICIPANT> m_readers = {nullptr};

  std::recursive_mutex m_mutex;
  MemoryPool<ParticipantProxyData, Config::SPDP_MAX_NUMBER_FOUND_PARTICIPANTS> m_remoteParticipants;
  //! When the two eviction budgets were last spent (under m_mutex): for a
  //! participant this one remembers evicting, and for one never evicted.
  std::chrono::steady_clock::time_point m_lastEvictionTimestamp{};
  std::chrono::steady_clock::time_point m_lastFreshEvictionTimestamp{};
  //! The participants evicted lately (under m_mutex). Two evictions per period
  //! at most, so one hold-off holds at most 2 * HOLDOFF / PERIOD of them: that
  //! many slots (+2) and none still held off is ever forgotten - a forgotten one
  //! would pass as a first-timer. Capped at 64 for an extreme hold-off.
  static constexpr std::size_t kRecentEvictions = std::min<std::size_t>(
      2 * (Config::SPDP_EVICT_READMIT_HOLDOFF_MS / Config::SPDP_RESEND_PERIOD_MS) + 2, 64);
  RecentEvictions<kRecentEvictions> m_recentEvictions{};
  //! Whether any user (non-builtin) endpoint of ours has a proxy of this
  //! participant, i.e. we exchange data with it. Takes m_mutex (recursive:
  //! callable from the eviction path that already holds it).
  bool hasUserEndpointProxyOf(const GuidPrefix_t &prefix);
  //! Clears the slot holding `endpoint` (an add that could not be announced).
  template <typename Slots, typename Endpoint> void releaseSlot(Slots &slots, Endpoint *endpoint);

  SPDPAgent m_spdpAgent;
  SEDPAgent m_sedpAgent;
};
} // namespace rtps

#endif // RTPS_PARTICIPANT_H
