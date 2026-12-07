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

#include "rtps/entities/Participant.hpp"
#include "rtps/entities/Reader.hpp"
#include "rtps/entities/Writer.hpp"
#include "rtps/messages/MessageReceiver.hpp"
#include "rtps/utils/Log.hpp"
#include <algorithm>
#include <mutex>

#if PARTICIPANT_VERBOSE && RTPS_GLOBAL_VERBOSE
#define PARTICIPANT_LOG(...) logger_.warn(__VA_ARGS__)
#else
#define PARTICIPANT_LOG(...)                                                                       \
  do {                                                                                             \
  } while (0)
#endif

using rtps::Participant;

Participant::Participant()
    : espp::BaseComponent("RtpsParticipant", espp::Logger::Verbosity::WARN)
    , m_guidPrefix(GUIDPREFIX_UNKNOWN)
    , m_participantId(PARTICIPANT_ID_INVALID)
    , m_receiver(this) {}
Participant::Participant(const GuidPrefix_t &guidPrefix, ParticipantId_t participantId)
    : espp::BaseComponent("RtpsParticipant", espp::Logger::Verbosity::WARN)
    , m_guidPrefix(guidPrefix)
    , m_participantId(participantId)
    , m_receiver(this) {}

Participant::~Participant() { m_spdpAgent.stop(); }

void Participant::reuse(const GuidPrefix_t &guidPrefix, ParticipantId_t participantId,
                        DomainId_t domainId, const Ip4AddressBytes &localIpAddress,
                        uint8_t localPrefixLength) {
  m_hasPreviousIncarnation = false;
  m_previousIncarnationPrefix = GuidPrefix_t{};
  m_guidPrefix = guidPrefix;
  m_participantId = participantId;
  m_domainId = domainId;
  m_localIpAddress = localIpAddress;
  m_localPrefixLength = localPrefixLength;
}

bool Participant::isValid() { return m_participantId != PARTICIPANT_ID_INVALID; }

std::array<uint8_t, 3> Participant::getNextUserEntityKey() {
  const auto result = m_nextUserEntityId;

  ++m_nextUserEntityId[2];
  if (m_nextUserEntityId[2] == 0) {
    ++m_nextUserEntityId[1];
    if (m_nextUserEntityId[1] == 0) {
      ++m_nextUserEntityId[0];
    }
  }
  return result;
}

bool Participant::registerOnNewPublisherMatchedCallback(void (*callback)(void *arg), void *args) {
  if (!m_hasBuilInEndpoints) {
    return false;
  }

  m_sedpAgent.registerOnNewPublisherMatchedCallback(callback, args);
  return true;
}

bool Participant::registerOnNewSubscriberMatchedCallback(void (*callback)(void *arg), void *args) {
  if (!m_hasBuilInEndpoints) {
    return false;
  }

  m_sedpAgent.registerOnNewSubscriberMatchedCallback(callback, args);
  return true;
}

rtps::Writer *Participant::addWriter(Writer *pWriter) {
  // Reserve the slot under m_mutex, but announce via the SEDP agent OUTSIDE
  // it: the agent locks SEDPAgent::m_mutex and then this mutex (its receive
  // handlers and matchKnownRemoteEndpoints() call back into this
  // participant), so nesting the agent call under m_mutex is a lock-order
  // inversion that deadlocks under concurrent discovery traffic. The global
  // order is SEDPAgent::m_mutex -> Participant::m_mutex, never the reverse.
  //
  // The agent's mutex is held across reservation, announcement and rollback
  // (taken first, in that global order, as deleteWriter() does): a receive
  // handler must not match a remote endpoint to a slot whose announcement is
  // then refused - the rollback would reset the writer with the only record
  // of that remote, which would never be matched again.
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  bool inserted = false;
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (unsigned int i = 0; i < m_writers.size(); i++) {
      if (m_writers[i] == nullptr) {
        m_writers[i] = pWriter;
        inserted = true;
        break;
      }
    }
  }
  if (!inserted) {
    return nullptr;
  }
  if (m_hasBuilInEndpoints && !m_sedpAgent.addWriter(*pWriter)) {
    // Not announced is not discoverable: give the slot back so the creation
    // fails cleanly (the SEDP agent said why).
    releaseSlot(m_writers, pWriter);
    return nullptr;
  }
  return pWriter;
}

bool Participant::isWritersFull() {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (unsigned int i = 0; i < m_writers.size(); i++) {
    if (m_writers[i] == nullptr) {
      return false;
    }
  }

  return true;
}

rtps::Reader *Participant::addReader(Reader *pReader) {
  // Slot under m_mutex, SEDP announcement outside it - see addWriter() for
  // the lock-order rationale (SEDPAgent::m_mutex must never be acquired while
  // holding m_mutex), and for why the agent's mutex is held across the whole
  // reservation / announcement / rollback.
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  bool inserted = false;
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (unsigned int i = 0; i < m_readers.size(); i++) {
      if (m_readers[i] == nullptr) {
        m_readers[i] = pReader;
        inserted = true;
        break;
      }
    }
  }
  if (!inserted) {
    return nullptr;
  }
  if (m_hasBuilInEndpoints && !m_sedpAgent.addReader(*pReader)) {
    releaseSlot(m_readers, pReader); // see addWriter()
    return nullptr;
  }
  return pReader;
}

template <typename Slots, typename Endpoint>
void Participant::releaseSlot(Slots &slots, Endpoint *endpoint) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto it = std::find(slots.begin(), slots.end(), endpoint);
  if (it != slots.end()) {
    *it = nullptr;
  }
}

bool Participant::deleteReader(Reader *reader) {
  // Membership check under m_mutex first (pointer identity - endpoints are
  // pooled objects owned by the Domain - which also guards the empty (nullptr)
  // slots the previous sequence-number comparison dereferenced).
  bool found = false;
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (unsigned int i = 0; i < m_readers.size(); i++) {
      if (m_readers[i] == reader) {
        found = true;
        break;
      }
    }
  }
  if (!found || reader == nullptr) {
    return false;
  }
  // Make the SEDP disposal and the slot removal ATOMIC by holding the agent's
  // mutex across both, in the global lock order (SEDPAgent::m_mutex ->
  // Participant::m_mutex, see addWriter()). Without this, a concurrent SEDP
  // receive handler could match a newly announced remote writer to this reader
  // in the window between its disposal and the slot-clear - consuming the
  // remote from the known-endpoint registry just before the reader vanishes, losing
  // that match for any replacement reader. Both mutexes are recursive, so the
  // agent's own lock in deleteReader() nests harmlessly.
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  if (!m_sedpAgent.deleteReader(reader)) {
    PARTICIPANT_LOG("Found reader but SEDP deletion failed");
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (unsigned int i = 0; i < m_readers.size(); i++) {
    if (m_readers[i] == reader) {
      m_readers[i] = nullptr;
      // The remote writers it matched went back to the registry
      // (SEDPAgent::deleteReader): another reader on the topic that found the
      // registry full when one was announced takes it now. Only once the slot
      // is clear - before, the walk would match them to this reader again.
      m_sedpAgent.retryKnownRemoteEndpoints();
      return true;
    }
  }
  return false;
}

bool Participant::deleteWriter(Writer *writer) {
  // Same structure and lock-order rationale as deleteReader().
  bool found = false;
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (unsigned int i = 0; i < m_writers.size(); i++) {
      if (m_writers[i] == writer) {
        found = true;
        break;
      }
    }
  }
  if (!found || writer == nullptr) {
    return false;
  }
  // Atomic disposal + slot removal under the agent's mutex, in the global lock
  // order (SEDPAgent::m_mutex -> Participant::m_mutex) - see deleteReader().
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  if (!m_sedpAgent.deleteWriter(writer)) {
    PARTICIPANT_LOG("Found writer but SEDP deletion failed");
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (unsigned int i = 0; i < m_writers.size(); i++) {
    if (m_writers[i] == writer) {
      m_writers[i] = nullptr;
      m_sedpAgent.retryKnownRemoteEndpoints(); // see deleteReader()
      return true;
    }
  }
  return false;
}

bool Participant::isReadersFull() {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (unsigned int i = 0; i < m_readers.size(); i++) {
    if (m_readers[i] == nullptr) {
      return false;
    }
  }

  return true;
}

rtps::Writer *Participant::getWriter(EntityId_t id) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_writers.size(); ++i) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    if (m_writers[i]->m_attributes.endpointGuid.entityId == id) {
      return m_writers[i];
    }
  }
  return nullptr;
}

rtps::Reader *Participant::getReader(EntityId_t id) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_readers.size(); ++i) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (m_readers[i]->m_attributes.endpointGuid.entityId == id) {
      return m_readers[i];
    }
  }
  return nullptr;
}

rtps::Reader *Participant::getReaderByWriterId(const Guid_t &guid) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_readers.size(); ++i) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (m_readers[i]->isProxy(guid)) {
      return m_readers[i];
    }
  }
  return nullptr;
}

// Generation-capturing lookup variants for the receive path. The generation is
// read while m_mutex is held, i.e. atomically with the slot still being
// registered: deleteReader()/deleteWriter() clear the slot under this mutex
// BEFORE reset() bumps the generation, so a pointer returned here always comes
// with the pre-deletion generation and a stale dispatch is rejected by the
// endpoint's *IfCurrent check.
rtps::Writer *Participant::getWriter(EntityId_t id, uint32_t &generation_out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  Writer *writer = getWriter(id);
  if (writer != nullptr) {
    generation_out = writer->generation();
  }
  return writer;
}

rtps::Reader *Participant::getReader(EntityId_t id, uint32_t &generation_out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  Reader *reader = getReader(id);
  if (reader != nullptr) {
    generation_out = reader->generation();
  }
  return reader;
}

rtps::Reader *Participant::getReaderByWriterId(const Guid_t &guid, uint32_t &generation_out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  Reader *reader = getReaderByWriterId(guid);
  if (reader != nullptr) {
    generation_out = reader->generation();
  }
  return reader;
}

std::size_t Participant::getReadersByWriterId(const Guid_t &guid, ReaderRefs &out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  std::size_t count = 0;
  for (size_t i = 0; i < m_readers.size() && count < out.size(); ++i) {
    if (m_readers[i] != nullptr && m_readers[i]->isProxy(guid)) {
      out[count++] = ReaderRef{m_readers[i], m_readers[i]->generation()};
    }
  }
  return count;
}

std::size_t Participant::getMatchingWriters(const TopicData &readerTopicData, Writers &out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  std::size_t count = 0;
  for (size_t i = 0; i < m_writers.size() && count < out.size(); ++i) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    if (m_writers[i]->m_attributes.matchesTopicOf(readerTopicData) &&
        (readerTopicData.reliabilityKind == ReliabilityKind_t::BEST_EFFORT ||
         m_writers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::RELIABLE)) {
      out[count++] = m_writers[i];
    }
  }
  return count;
}

std::size_t Participant::getMatchingWriters(const TopicDataCompressed &readerTopicData,
                                            Writers &out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  std::size_t count = 0;
  for (size_t i = 0; i < m_writers.size() && count < out.size(); ++i) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    if (readerTopicData.matchesTopicOf(m_writers[i]->m_attributes) &&
        (readerTopicData.is_reliable == false ||
         m_writers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::RELIABLE)) {
      out[count++] = m_writers[i];
    }
  }
  return count;
}

std::size_t Participant::getMatchingReaders(const TopicData &writerTopicData, Readers &out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  std::size_t count = 0;
  for (size_t i = 0; i < m_readers.size() && count < out.size(); ++i) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (m_readers[i]->m_attributes.matchesTopicOf(writerTopicData) &&
        (writerTopicData.reliabilityKind == ReliabilityKind_t::RELIABLE ||
         m_readers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::BEST_EFFORT)) {
      out[count++] = m_readers[i];
    }
  }
  return count;
}

std::size_t Participant::getMatchingReaders(const TopicDataCompressed &writerTopicData,
                                            Readers &out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  std::size_t count = 0;
  for (size_t i = 0; i < m_readers.size() && count < out.size(); ++i) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (writerTopicData.matchesTopicOf(m_readers[i]->m_attributes) &&
        (writerTopicData.is_reliable == true ||
         m_readers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::BEST_EFFORT)) {
      out[count++] = m_readers[i];
    }
  }
  return count;
}

rtps::Writer *Participant::getMatchingWriter(const TopicData &readerTopicData) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_writers.size(); ++i) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    if (m_writers[i]->m_attributes.matchesTopicOf(readerTopicData) &&
        (readerTopicData.reliabilityKind == ReliabilityKind_t::BEST_EFFORT ||
         m_writers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::RELIABLE)) {
      return m_writers[i];
    }
  }
  return nullptr;
}

rtps::Reader *Participant::getMatchingReader(const TopicData &writerTopicData) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_readers.size(); ++i) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (m_readers[i]->m_attributes.matchesTopicOf(writerTopicData) &&
        (writerTopicData.reliabilityKind == ReliabilityKind_t::RELIABLE ||
         m_readers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::BEST_EFFORT)) {
      return m_readers[i];
    }
  }
  return nullptr;
}

rtps::Writer *Participant::getMatchingWriter(const TopicDataCompressed &readerTopicData) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_writers.size(); ++i) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    if (readerTopicData.matchesTopicOf(m_writers[i]->m_attributes) &&
        (readerTopicData.is_reliable == false ||
         m_writers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::RELIABLE)) {
      return m_writers[i];
    }
  }
  return nullptr;
}

rtps::Reader *Participant::getMatchingReader(const TopicDataCompressed &writerTopicData) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_readers.size(); ++i) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (writerTopicData.matchesTopicOf(m_readers[i]->m_attributes) &&
        (writerTopicData.is_reliable == true ||
         m_readers[i]->m_attributes.reliabilityKind == ReliabilityKind_t::BEST_EFFORT)) {
      return m_readers[i];
    }
  }
  return nullptr;
}

bool Participant::addNewRemoteParticipant(const ParticipantProxyData &remotePart) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  return m_remoteParticipants.add(remotePart);
}

bool Participant::removeRemoteParticipant(const GuidPrefix_t &prefix) {
  // Documented global lock order: SEDPAgent::m_mutex BEFORE
  // Participant::m_mutex. The removal below calls into the SEDP agent
  // (forgetRemoteEndpointsOfParticipant takes its mutex), so acquire the
  // agent mutex first - taking m_mutex alone here and letting the nested call
  // grab the agent mutex would be an ABBA inversion against the SEDP receive
  // handlers, which hold the agent mutex and call findRemoteParticipant()
  // (m_mutex). Callers must not already hold m_mutex without the agent mutex.
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToRemove = [&](const ParticipantProxyData &proxy) {
    return proxy.m_guid.prefix == prefix;
  };
  auto thunk = [](void *arg, const ParticipantProxyData &value) {
    return (*static_cast<decltype(isElementToRemove) *>(arg))(value);
  };
  removeAllProxiesOfParticipant(prefix);
  m_sedpAgent.forgetRemoteEndpointsOfParticipant(prefix);
  const bool removed = m_remoteParticipants.remove(thunk, &isElementToRemove);
  // Its proxies are gone: endpoints that found no room in a pool take the
  // freed slots (after the registry no longer lists this participant's own).
  m_sedpAgent.retryKnownRemoteEndpoints();
  return removed;
}

void Participant::removeAllProxiesOfParticipant(const GuidPrefix_t &prefix) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (unsigned int i = 0; i < m_readers.size(); i++) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    m_readers[i]->removeAllProxiesOfParticipant(prefix);
  }

  for (unsigned int i = 0; i < m_writers.size(); i++) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    m_writers[i]->removeAllProxiesOfParticipant(prefix);
  }
}

bool Participant::removeProxyFromAllEndpoints(const Guid_t &guid) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  bool removed = false;
  for (unsigned int i = 0; i < m_writers.size(); i++) {
    if (m_writers[i] == nullptr) {
      continue;
    }
    if (m_writers[i]->removeProxy(guid)) {
      removed = true;
      PARTICIPANT_LOG("Removing proxy for writer [{}, {}], proxies left = {}",
                      m_writers[i]->m_attributes.topicName, m_writers[i]->m_attributes.typeName,
                      (int)m_writers[i]->getProxiesCount());
    }
  }

  for (unsigned int i = 0; i < m_readers.size(); i++) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (m_readers[i]->removeProxy(guid)) {
      removed = true;
      PARTICIPANT_LOG("Removing proxy for reader [{}, {}], proxies left = {}",
                      m_readers[i]->m_attributes.topicName, m_readers[i]->m_attributes.typeName,
                      (int)m_readers[i]->getProxiesCount());
    }
  }
  return removed;
}

const rtps::ParticipantProxyData *Participant::findRemoteParticipant(const GuidPrefix_t &prefix) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ParticipantProxyData &proxy) {
    return proxy.m_guid.prefix == prefix;
  };
  auto thunk = [](void *arg, const ParticipantProxyData &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_remoteParticipants.find(thunk, &isElementToFind);
}

bool Participant::copyRemoteParticipant(const GuidPrefix_t &prefix, ParticipantProxyData &out) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  const ParticipantProxyData *remote = findRemoteParticipant(prefix);
  if (remote == nullptr) {
    return false;
  }
  out = *remote;
  return true;
}

Participant::AnnouncementVerdict Participant::noteRemoteParticipantAnnouncement(
    const GuidPrefix_t &prefix, const SequenceNumber_t &sn, const ParticipantProxyData *announced) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ParticipantProxyData &proxy) {
    return proxy.m_guid.prefix == prefix;
  };
  auto thunk = [](void *arg, const ParticipantProxyData &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  auto remoteParticipant = m_remoteParticipants.find(thunk, &isElementToFind);
  if (remoteParticipant == nullptr) {
    return AnnouncementVerdict::Unknown;
  }
  if (SPDPAgent::isRestart(sn, remoteParticipant->m_lastSpdpSn)) {
    return AnnouncementVerdict::Restart;
  }
  // Only a newer announcement may move it: one delayed in the network, from
  // before the move, must not take it back. And only to somewhere reachable.
  if (announced != nullptr && remoteParticipant->m_lastSpdpSn < sn &&
      !remoteParticipant->hasSameUnicastLocators(*announced) &&
      std::any_of(announced->m_metatrafficUnicastLocatorList.begin(),
                  announced->m_metatrafficUnicastLocatorList.end(),
                  [](const LocatorIPv4 &l) { return l.isValid(); })) {
    return AnnouncementVerdict::Moved;
  }
  remoteParticipant->onAliveSignal();
  if (remoteParticipant->m_lastSpdpSn < sn) {
    remoteParticipant->m_lastSpdpSn = sn;
  }
  return AnnouncementVerdict::Known;
}

namespace {
// The locator of `list` traffic goes to, chosen as on discovery
// (SPDPAgent::addProxiesForBuiltInEndpoints, endpointUnicastLocator): one on
// our subnet first, else any valid one; nullptr when there is none.
const rtps::LocatorIPv4 *
chooseUnicastLocator(const std::array<rtps::LocatorIPv4, rtps::Config::SPDP_MAX_NUM_LOCATORS> &list,
                     const rtps::Ip4AddressBytes &localIp, uint8_t localPrefixLength) {
  auto found = std::find_if(list.begin(), list.end(), [&](const rtps::LocatorIPv4 &l) {
    return l.isValid() && l.isSameSubnet(localIp, localPrefixLength);
  });
  if (found == list.end()) {
    found = std::find_if(list.begin(), list.end(),
                         [](const rtps::LocatorIPv4 &l) { return l.isValid(); });
  }
  return found != list.end() ? &*found : nullptr;
}

// Every valid address of `list` that `announced` lists in neither unicast list.
void collectGoneAddresses(
    const std::array<rtps::LocatorIPv4, rtps::Config::SPDP_MAX_NUM_LOCATORS> &list,
    const rtps::ParticipantProxyData &announced, rtps::LocatorRelocation &relocation) {
  const auto lists = std::array{&announced.m_metatrafficUnicastLocatorList,
                                &announced.m_defaultUnicastLocatorList};
  for (const auto &old : list) {
    if (!old.isValid() || relocation.isGone(old.address) ||
        relocation.numGone >= relocation.gone.size()) {
      continue;
    }
    const bool still = std::any_of(lists.begin(), lists.end(), [&old](const auto *l) {
      return std::any_of(l->begin(), l->end(), [&old](const rtps::LocatorIPv4 &n) {
        return n.isValid() && n.address == old.address;
      });
    });
    if (!still) {
      relocation.gone[relocation.numGone++] = old.address;
    }
  }
}
} // namespace

bool Participant::relocateRemoteParticipant(const ParticipantProxyData &announced,
                                            const SequenceNumber_t &sn) {
  // Lock order as removeRemoteParticipant(): the SEDP agent's mutex first
  // (the registry of known remote endpoints is relocated below), then ours.
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  const GuidPrefix_t &prefix = announced.m_guid.prefix;
  auto isElementToFind = [&](const ParticipantProxyData &proxy) {
    return proxy.m_guid.prefix == prefix;
  };
  auto thunk = [](void *arg, const ParticipantProxyData &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  ParticipantProxyData *remote = m_remoteParticipants.find(thunk, &isElementToFind);
  if (remote == nullptr) {
    return false; // forgotten meanwhile (lease sweep, dispose)
  }

  LocatorRelocation relocation;
  collectGoneAddresses(remote->m_metatrafficUnicastLocatorList, announced, relocation);
  collectGoneAddresses(remote->m_defaultUnicastLocatorList, announced, relocation);
  if (const LocatorIPv4 *meta = chooseUnicastLocator(announced.m_metatrafficUnicastLocatorList,
                                                     m_localIpAddress, m_localPrefixLength)) {
    relocation.metatraffic = *meta;
  }
  if (const LocatorIPv4 *previous = chooseUnicastLocator(remote->m_defaultUnicastLocatorList,
                                                         m_localIpAddress, m_localPrefixLength)) {
    relocation.previousDefault = *previous;
  }
  if (const LocatorIPv4 *user = chooseUnicastLocator(announced.m_defaultUnicastLocatorList,
                                                     m_localIpAddress, m_localPrefixLength)) {
    relocation.newDefault = *user;
    relocation.userAddress = user->address;
    relocation.hasUserAddress = true;
  } else if (relocation.metatraffic.isValid()) {
    // No default locator announced: its user traffic goes where its metatraffic does.
    relocation.userAddress = relocation.metatraffic.address;
    relocation.hasUserAddress = true;
  }

  const LocatorIPv4 *before = chooseUnicastLocator(remote->m_metatrafficUnicastLocatorList,
                                                   m_localIpAddress, m_localPrefixLength);
  const LocatorIPv4 from = before != nullptr ? *before : LocatorIPv4{};
  remote->m_metatrafficUnicastLocatorList = announced.m_metatrafficUnicastLocatorList;
  remote->m_metatrafficMulticastLocatorList = announced.m_metatrafficMulticastLocatorList;
  remote->m_defaultUnicastLocatorList = announced.m_defaultUnicastLocatorList;
  remote->m_defaultMulticastLocatorList = announced.m_defaultMulticastLocatorList;
  remote->onAliveSignal();
  if (remote->m_lastSpdpSn < sn) {
    remote->m_lastSpdpSn = sn;
  }

  int moved = 0;
  for (auto *reader : m_readers) {
    if (reader != nullptr) {
      moved += reader->relocateProxiesOfParticipant(prefix, relocation);
    }
  }
  for (auto *writer : m_writers) {
    if (writer != nullptr) {
      moved += writer->relocateProxiesOfParticipant(prefix, relocation);
    }
  }
  const int records =
      m_sedpAgent.relocateKnownRemoteEndpointsOfParticipantLocked(prefix, relocation);
  const auto &to = relocation.metatraffic;
  logger_.warn("Remote participant {:02x}{:02x}{:02x}{:02x}... announced other unicast locators "
               "(metatraffic {}.{}.{}.{}:{} -> {}.{}.{}.{}:{}): {} of its proxies and {} of its "
               "endpoint records follow it",
               prefix.id[0], prefix.id[1], prefix.id[2], prefix.id[3], from.address[0],
               from.address[1], from.address[2], from.address[3], from.port, to.address[0],
               to.address[1], to.address[2], to.address[3], to.port, moved, records);
  return true;
}

void Participant::changeIdentity(const GuidPrefix_t &prefix, const Ip4AddressBytes &address,
                                 uint8_t prefixLength) {
  // Lock order: SPDP agent -> SEDP agent -> participant (as on discovery).
  std::lock_guard<std::recursive_mutex> spdp_lock(m_spdpAgent.m_mutex);
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  std::lock_guard<std::recursive_mutex> lock(m_mutex);

  // Every remote participant knows us by the old identity: forget them all
  // (their proxies at our endpoints and the registry's records go with them);
  // they are rediscovered under the new one. The whole pool is drained, one at
  // a time: with RTPS_STORAGE_DYNAMIC it can hold more than its initial
  // capacity.
  while (m_remoteParticipants.begin() != m_remoteParticipants.end()) {
    const GuidPrefix_t remote = (*m_remoteParticipants.begin()).m_guid.prefix;
    if (!removeRemoteParticipant(remote)) {
      // Never expected (it was just found); stop rather than spin, and say so.
      logger_.error("changeIdentity: could not remove remote participant "
                    "{:02x}{:02x}{:02x}{:02x}...; {} remote participants left behind",
                    remote.id[0], remote.id[1], remote.id[2], remote.id[3],
                    m_remoteParticipants.getNumElements());
      break;
    }
  }

  // The identity before this one may not be disposed yet (two moves before
  // an announcement): dispose it now, while it is still the previous one.
  m_spdpAgent.flushPreviousIncarnationDispose();
  m_previousIncarnationPrefix = m_guidPrefix;
  m_hasPreviousIncarnation = true;
  m_guidPrefix = prefix;
  m_localIpAddress = address;
  m_localPrefixLength = prefixLength;
  for (auto *writer : m_writers) {
    if (writer != nullptr) {
      writer->changeIdentity(prefix, address); // the SEDP writers' histories too
    }
  }
  for (auto *reader : m_readers) {
    if (reader != nullptr) {
      reader->changeIdentity(prefix, address);
    }
  }
  // Announce the user endpoints under the new identity (the SEDP agent skips
  // the builtin ones), in creation order.
  for (auto *writer : m_writers) {
    if (writer != nullptr && writer->isInitialized() && !m_sedpAgent.addWriter(*writer)) {
      logger_.error("Could not announce writer '{}' under the new identity",
                    writer->m_attributes.topicName);
    }
  }
  for (auto *reader : m_readers) {
    if (reader != nullptr && reader->isInitialized() && !m_sedpAgent.addReader(*reader)) {
      logger_.error("Could not announce reader '{}' under the new identity",
                    reader->m_attributes.topicName);
    }
  }
  m_spdpAgent.onIdentityChanged();
}

int Participant::relocateRemoteEndpoint(const Guid_t &guid, const LocatorIPv4 &locator) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  int moved = 0;
  for (auto *reader : m_readers) {
    if (reader != nullptr && reader->relocateProxy(guid, locator)) {
      ++moved;
    }
  }
  for (auto *writer : m_writers) {
    if (writer != nullptr && writer->relocateProxy(guid, locator)) {
      ++moved;
    }
  }
  return moved;
}

void Participant::refreshRemoteParticipantLiveliness(const GuidPrefix_t &prefix) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ParticipantProxyData &proxy) {
    return proxy.m_guid.prefix == prefix;
  };
  auto thunk = [](void *arg, const ParticipantProxyData &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };

  auto remoteParticipant = m_remoteParticipants.find(thunk, &isElementToFind);
  if (remoteParticipant != nullptr) {
    remoteParticipant->onAliveSignal();
  }
}

bool Participant::hasReaderWithMulticastLocator(const std::array<uint8_t, 4> &address) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (size_t i = 0; i < m_readers.size(); i++) {
    if (m_readers[i] == nullptr) {
      continue;
    }
    if (m_readers[i]->m_attributes.multicastLocator.getIp4AddressBytes() == address) {
      return true;
    }
  }
  return false;
}

uint32_t Participant::getRemoteParticipantCount() {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  return m_remoteParticipants.getNumElements();
}

rtps::MessageReceiver *Participant::getMessageReceiver() { return &m_receiver; }

bool Participant::checkAndResetHeartbeats() {
  // Phase 1 - SCAN ONLY. Lock order: SPDP-agent mutex BEFORE the participant
  // mutex, matching the SPDP receive path (handleSPDPPackage holds the agent
  // mutex and then calls findRemoteParticipant, which takes m_mutex). The
  // expired participant is only SELECTED here; the removal itself must run
  // with these locks RELEASED, because removeRemoteParticipant() acquires the
  // SEDP-agent mutex before m_mutex (the documented global order) - removing
  // while m_mutex is held would be an ABBA inversion against the SEDP receive
  // handlers, which hold the SEDP mutex and call findRemoteParticipant().
  // Every expired participant goes in this one call, each with the locks
  // released for its removal: with one removal per call, a crowd of peers
  // that left together (every ros2 CLI process is one) was forgotten one per
  // liveliness round, i.e. (SPDP_CYCLECOUNT_HEARTBEAT + 1) * SPDP_RESEND_PERIOD
  // each, and the pool stayed full for a dozen rounds after a dozen left,
  // rejecting the next peer to arrive (seen in the QEMU interop matrix).
  for (;;) {
    GuidPrefix_t expiredPrefix{};
    bool haveExpired = false;
    {
      std::lock_guard<std::recursive_mutex> lock1(m_spdpAgent.m_mutex);
      std::lock_guard<std::recursive_mutex> lock2(m_mutex);
      PARTICIPANT_LOG("Have {} remote participants",
                      (unsigned int)m_remoteParticipants.getNumElements());
      PARTICIPANT_LOG("Known remote writers/readers, {} / {}",
                      static_cast<unsigned int>(m_sedpAgent.getNumKnownRemoteWriters()),
                      static_cast<unsigned int>(m_sedpAgent.getNumKnownRemoteReaders()));
      for (auto &remote : m_remoteParticipants) {
        PARTICIPANT_LOG("Remote GUID = {} {} {} {} | Age = {} [ms]", remote.m_guid.prefix.id[4],
                        remote.m_guid.prefix.id[5], remote.m_guid.prefix.id[6],
                        remote.m_guid.prefix.id[7],
                        (unsigned int)remote.getAliveSignalAgeInMilliseconds());
        if (remote.isAlive()) {
          continue;
        }
        PARTICIPANT_LOG("removing remote participant");
        expiredPrefix = remote.m_guid.prefix;
        haveExpired = true;
        break;
      }
    }
    if (!haveExpired) {
      return true;
    }
    // Phase 2 - remove with no locks held (a liveness refresh racing this
    // window loses by design: the lease already expired, and SPDP rediscovery
    // re-adds the participant).
    if (!removeRemoteParticipant(expiredPrefix)) {
      return false;
    }
  }
}

// The builtin discovery endpoints hold a proxy for every remote participant, so
// only the user endpoints tell whether we have a use for one. The endpoint
// locks nest under m_mutex here as they do in removeAllProxiesOfParticipant().
bool Participant::hasUserEndpointProxyOf(const GuidPrefix_t &prefix) {
  // m_writers / m_readers change under m_mutex (endpoint creation and
  // removal); recursive, so the eviction path that already holds it is fine
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (auto *writer : m_writers) {
    if (writer != nullptr && writer->isInitialized() && !writer->isBuiltinEndpoint() &&
        writer->hasProxyOfParticipant(prefix)) {
      return true;
    }
  }
  for (auto *reader : m_readers) {
    if (reader != nullptr && reader->isInitialized() && !reader->isBuiltinEndpoint() &&
        reader->hasProxyOfParticipant(prefix)) {
      return true;
    }
  }
  return false;
}

bool Participant::evictUnusedRemoteParticipant(const GuidPrefix_t &newcomer, GuidPrefix_t &evicted,
                                               const char *reason) {
  if (!Config::SPDP_EVICT_UNUSED_PARTICIPANTS) {
    return false;
  }
  // The SEDP agent mutex is held from the selection through the removal: the
  // SEDP receive handlers hold it while they match a remote endpoint to one of
  // our user endpoints, so with it held nothing can turn the selected victim
  // into a participant we talk to between the check below and the removal.
  // The caller (SPDPAgent::processProxyData) holds the SPDP agent mutex; the
  // documented order is SPDP agent -> SEDP agent -> Participant, which this
  // follows (both mutexes are recursive: removeRemoteParticipant() re-takes
  // them in the same order).
  std::lock_guard<std::recursive_mutex> sedp_lock(m_sedpAgent.getMutex());
  // Phase 1 - SELECT under m_mutex.
  GuidPrefix_t victim{};
  bool victimExpired = false;
  bool known = false; // the newcomer is a former evictee (its budget)
  uint32_t victimAge = 0;
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    bool have = false;
    const auto now = std::chrono::steady_clock::now();
    // Who is asking: a participant evicted lately is held off (it is unused,
    // and letting it displace another unused one at once is how the rejected
    // peers of a too-big domain took turns ahead of a newcomer); otherwise one
    // eviction per announcement period from the budget of its kind - former
    // evictees and never-evicted participants each have their own - which
    // bounds how often an unused one is swapped for another unused one without
    // letting either kind starve the other (see RecentEvictions).
    known = m_recentEvictions.lastEviction(newcomer).has_value();
    using Gate = decltype(m_recentEvictions)::Gate;
    switch (
        m_recentEvictions.gate(newcomer, now, m_lastEvictionTimestamp, m_lastFreshEvictionTimestamp,
                               std::chrono::milliseconds(Config::SPDP_RESEND_PERIOD_MS),
                               std::chrono::milliseconds(Config::SPDP_EVICT_READMIT_HOLDOFF_MS))) {
    case Gate::HeldOff:
      // Compiled out unless PARTICIPANT_VERBOSE: this runs on a receive worker
      // whose stack is sized for the engine, not for a second formatted log
      // beside the eviction warning (the first build with one here overflowed
      // rtps_worker_0 in the QEMU suite).
      PARTICIPANT_LOG("{}: not evicting for a participant itself evicted less than {} ms ago",
                      reason != nullptr ? reason : "no room for a new remote participant",
                      static_cast<unsigned int>(Config::SPDP_EVICT_READMIT_HOLDOFF_MS));
      return false;
    case Gate::Cooldown:
      return false;
    case Gate::Proceed:
      break;
    }
    for (auto &remote : m_remoteParticipants) {
      if (remote.m_guid.prefix == newcomer) {
        continue; // already in the pool (its builtin proxies did not fit): never its own victim
      }
      if (!remote.isAlive()) {
        // past its lease already: the liveliness sweep would forget it soon
        const uint32_t age = remote.getAliveSignalAgeInMilliseconds();
        if (!victimExpired || age > victimAge) {
          victim = remote.m_guid.prefix;
          victimAge = age;
          victimExpired = true;
          have = true;
        }
        continue;
      }
      if (victimExpired) {
        continue; // an expired participant beats any live one
      }
      const uint32_t age = remote.getDiscoveredAgeInMilliseconds();
      if (age < Config::SPDP_EVICT_MIN_AGE_MS) {
        continue; // its endpoint announcements may still be on the way
      }
      if (hasUserEndpointProxyOf(remote.m_guid.prefix)) {
        continue; // we exchange data with it
      }
      if (!have || age > victimAge) {
        victim = remote.m_guid.prefix;
        victimAge = age;
        have = true;
      }
    }
    if (!have) {
      return false;
    }
  }
  // Phase 2 - remove with m_mutex released (see above). The cooldown starts
  // only once the removal succeeded, so a failed one does not throttle the
  // next attempt.
  if (!removeRemoteParticipant(victim)) {
    return false;
  }
  unsigned int inPool = 0;
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    const auto now = std::chrono::steady_clock::now();
    (known ? m_lastEvictionTimestamp : m_lastFreshEvictionTimestamp) = now;
    m_recentEvictions.note(victim, now);
    inPool = static_cast<unsigned int>(m_remoteParticipants.getNumElements());
  }
  // The logger formats at run time (fmt::vformat): keep the placeholder count
  // and the argument count in step, a mismatch throws and, with exceptions
  // off on the target, aborts (it did, once).
  logger_.warn("{}: forgot {} participant {:02x}{:02x}{:02x}{:02x} ({} s since {}) to make "
               "room for a new one. The pool holds {} of {}; for a domain this big raise "
               "SPDP_MAX_NUMBER_FOUND_PARTICIPANTS and the builtin proxy pools "
               "(NUM_WRITER_PROXIES_PER_READER, NUM_READER_PROXIES_PER_WRITER)",
               reason != nullptr ? reason : "no room for a new remote participant",
               victimExpired ? "an expired" : "an unused", victim.id[4], victim.id[5], victim.id[6],
               victim.id[7], victimAge / 1000,
               victimExpired ? "its last announcement" : "discovery", inPool,
               static_cast<unsigned int>(Config::SPDP_MAX_NUMBER_FOUND_PARTICIPANTS));
  evicted = victim;
  return true;
}

void Participant::printInfo() {

  uint32_t max_reader_proxies = 0;
  for (unsigned int i = 0; i < m_readers.size(); i++) {
    if (m_readers[i] != nullptr && m_readers[i]->isInitialized()) {
      if (m_hasBuilInEndpoints && i < 3) {
#ifdef PARTICIPANT_PRINTINFO_LONG
        if (m_readers[i]->m_attributes.endpointGuid.entityId ==
            ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER) {
          PARTICIPANT_LOG("Reader {}: SPDP BUILTIN READER | Remote Proxies = {}", i,
                          static_cast<int>(m_readers[i]->getProxiesCount()));
        }
        if (m_readers[i]->m_attributes.endpointGuid.entityId ==
            ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER) {
          PARTICIPANT_LOG("Reader {}: SEDP PUBLICATION READER | Remote Proxies = {}", i,
                          static_cast<int>(m_readers[i]->getProxiesCount()));
        }
        if (m_readers[i]->m_attributes.endpointGuid.entityId ==
            ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_READER) {
          PARTICIPANT_LOG("Reader {}: SEDP SUBSCRIPTION READER | Remote Proxies = {}", i,
                          static_cast<int>(m_readers[i]->getProxiesCount()));
        }
#endif
        continue;
      }

      max_reader_proxies = std::max(max_reader_proxies, m_readers[i]->getProxiesCount());
#ifdef PARTICIPANT_PRINTINFO_LONG
      PARTICIPANT_LOG("Reader {}: Topic = {} | Type = {} | Remote Proxies = {} | SEDP "
                      "SN = {}",
                      i, m_readers[i]->m_attributes.topicName, m_readers[i]->m_attributes.typeName,
                      static_cast<int>(m_readers[i]->getProxiesCount()),
                      static_cast<int>(m_readers[i]->getSEDPSequenceNumber().low));
#endif
    }
  }

  uint32_t max_writer_proxies = 0;
  for (unsigned int i = 0; i < m_writers.size(); i++) {

    if (m_hasBuilInEndpoints && i < 3) {
#ifdef PARTICIPANT_PRINTINFO_LONG
      if (m_writers[i]->m_attributes.endpointGuid.entityId ==
          ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER) {
        PARTICIPANT_LOG("Writer {}: SPDP WRITER | Remote Proxies = {}", i,
                        static_cast<int>(m_writers[i]->getProxiesCount()));
      }
      if (m_writers[i]->m_attributes.endpointGuid.entityId ==
          ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER) {
        PARTICIPANT_LOG("Writer {}: SEDP PUBLICATION WRITER | Remote Proxies = {}", i,
                        static_cast<int>(m_writers[i]->getProxiesCount()));
      }
      if (m_writers[i]->m_attributes.endpointGuid.entityId ==
          ENTITYID_SEDP_BUILTIN_SUBSCRIPTIONS_WRITER) {
        PARTICIPANT_LOG("Writer {}: SEDP SUBSCRIPTION WRITER | Remote Proxies = {}", i,
                        static_cast<int>(m_writers[i]->getProxiesCount()));
      }
#endif
      continue;
    }

    if (m_writers[i] != nullptr && m_writers[i]->isInitialized()) {
      max_writer_proxies = std::max(max_writer_proxies, m_writers[i]->getProxiesCount());
#ifdef PARTICIPANT_PRINTINFO_LONG
      PARTICIPANT_LOG("Writer {}: Topic = {} | Type = {} | Remote Proxies = {} | SEDP "
                      "SN = {}",
                      i, m_writers[i]->m_attributes.topicName, m_writers[i]->m_attributes.typeName,
                      static_cast<int>(m_writers[i]->getProxiesCount()),
                      static_cast<int>(m_writers[i]->getSEDPSequenceNumber().low));
#endif
    }
  }

  PARTICIPANT_LOG("Max Writer Proxies {}", max_writer_proxies);
  PARTICIPANT_LOG("Max Reader Proxies {}", max_reader_proxies);
  PARTICIPANT_LOG("Known Remote Readers = {}",
                  static_cast<int>(m_sedpAgent.getNumKnownRemoteReaders()));
  PARTICIPANT_LOG("Known Remote Writers = {}",
                  static_cast<int>(m_sedpAgent.getNumKnownRemoteWriters()));
  PARTICIPANT_LOG("Remote Participants = {}",
                  static_cast<int>(m_remoteParticipants.getNumElements()));
}

rtps::SPDPAgent &Participant::getSPDPAgent() { return m_spdpAgent; }

void Participant::addBuiltInEndpoints(BuiltInEndpoints &endpoints) {
  // Only the flag needs m_mutex. The agent init()s register reader callbacks
  // (Reader::m_callback_mutex) and the add*() calls take the SEDP/participant
  // locks themselves; running them under m_mutex would establish a
  // participant -> callback-mutex (and participant -> SEDP) order that
  // inverts the discovery receive path (callback/SEDP mutex -> participant)
  // and could deadlock init against a concurrently arriving SPDP/SEDP
  // datagram.
  {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    m_hasBuilInEndpoints = true;
  }
  m_spdpAgent.init(*this, endpoints);
  m_sedpAgent.init(*this, endpoints);

  // This needs to be done after initializing the agents
  addWriter(endpoints.spdpWriter);
  addReader(endpoints.spdpReader);
  addWriter(endpoints.sedpPubWriter);
  addReader(endpoints.sedpPubReader);
  addWriter(endpoints.sedpSubWriter);
  addReader(endpoints.sedpSubReader);
}

void Participant::newMessage(const uint8_t *data, DataSize_t size) {
  if (!m_receiver.processMessage(data, size)) {
    PARTICIPANT_LOG("MESSAGE PROCESSING FAILED");
  }
}
