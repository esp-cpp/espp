#include "rtps/utils/Log.hpp"
#include <algorithm>
#include <mutex>
#include <rtps/config.hpp>
#include <rtps/entities/ReaderProxy.hpp>
#include <rtps/entities/StatefulWriter.hpp>
#include <rtps/entities/Writer.hpp>
#include <rtps/storages/MemoryPool.hpp>

using namespace rtps;

Writer::Writer()
    : espp::BaseComponent("RtpsWriter", espp::Logger::Verbosity::WARN) {}

bool rtps::Writer::addNewMatchedReader(const ReaderProxy &newProxy) {
  INIT_GUARD();
#if SFW_VERBOSE && RTPS_GLOBAL_VERBOSE
  SFW_LOG("New reader added with id: ");
  printGuid(newProxy.remoteReaderGuid);
#endif
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  bool success = m_proxies.add(newProxy);
  if (!m_enforceUnicast) {
    manageSendOptions();
  }
  return success;
}

bool rtps::Writer::isProxy(const Guid_t &guid) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  return std::any_of(m_proxies.begin(), m_proxies.end(),
                     [&](const ReaderProxy &proxy) { return proxy.remoteReaderGuid == guid; });
}

bool rtps::Writer::removeProxy(const Guid_t &guid) {
  INIT_GUARD()
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToRemove = [&](const ReaderProxy &proxy) { return proxy.remoteReaderGuid == guid; };
  auto thunk = [](void *arg, const ReaderProxy &value) {
    return (*static_cast<decltype(isElementToRemove) *>(arg))(value);
  };

  const bool ret = m_proxies.remove(thunk, &isElementToRemove);
  if (ret) {
    // Only a removal changes the multicast grouping. A peer disposes every
    // endpoint it has, nearly none matched to this writer, and the
    // recomputation is quadratic in the writer's proxies.
    resetSendOptions();
  }
  return ret;
}

uint32_t rtps::Writer::getProxiesCount() {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  return m_proxies.getNumElements();
}

void rtps::Writer::resetSendOptions() {
  INIT_GUARD()
  for (auto &proxy : m_proxies) {
    proxy.suppressUnicast = false;
    proxy.useMulticast = false;
    proxy.unknown_eid = false;
  }
  manageSendOptions();
}

const rtps::CacheChange *rtps::Writer::newChange(ChangeKind_t kind, const uint8_t *data,
                                                 DataSize_t size) {
  return newChange(kind, data, size, false, false);
}

void rtps::Writer::manageSendOptions() {
  INIT_GUARD();
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (auto &proxy : m_proxies) {
    if (proxy.remoteMulticastLocator.kind == LocatorKind_t::LOCATOR_KIND_INVALID) {
      proxy.suppressUnicast = false;
      proxy.useMulticast = false;
    } else {
      bool found = false;
      for (auto &avproxy : m_proxies) {
        if (avproxy.remoteMulticastLocator.kind == LocatorKind_t::LOCATOR_KIND_UDPv4 &&
            avproxy.remoteMulticastLocator.getIp4AddressBytes() ==
                proxy.remoteMulticastLocator.getIp4AddressBytes() &&
            avproxy.remoteLocator.getIp4AddressBytes() !=
                proxy.remoteLocator.getIp4AddressBytes()) {
          if (avproxy.suppressUnicast == false) {
            avproxy.useMulticast = false;
            avproxy.suppressUnicast = true;
            proxy.useMulticast = true;
            proxy.suppressUnicast = true;
            if (avproxy.remoteReaderGuid.entityId != proxy.remoteReaderGuid.entityId) {
              proxy.unknown_eid = true;
            }
          }
          found = true;
        }
      }
      if (!found) {
        proxy.useMulticast = false;
        proxy.suppressUnicast = false;
      }
    }
  }
}

void rtps::Writer::removeAllProxiesOfParticipant(const GuidPrefix_t &guidPrefix) {
  INIT_GUARD();
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToRemove = [&](const ReaderProxy &proxy) {
    return proxy.remoteReaderGuid.prefix == guidPrefix;
  };
  auto thunk = [](void *arg, const ReaderProxy &value) {
    return (*static_cast<decltype(isElementToRemove) *>(arg))(value);
  };

  m_proxies.remove(thunk, &isElementToRemove);
  resetSendOptions();
}

void rtps::Writer::changeIdentity(const GuidPrefix_t &prefix, const Ip4AddressBytes &address) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  if (!m_is_initialized_) {
    return;
  }
  const GuidPrefix_t old = m_attributes.endpointGuid.prefix;
  m_attributes.endpointGuid.prefix = prefix;
  moveOwnLocator(m_attributes.unicastLocator, address);
  for (auto &proxy : m_proxies) {
    if (proxy.remoteReaderGuid.prefix == old) {
      proxy.remoteReaderGuid.prefix = prefix; // our own participant's endpoint
    }
  }
  dropHistory();
  m_nextSequenceNumberToSend = {0, 1};
  resetSendOptions();
}

int rtps::Writer::relocateProxiesOfParticipant(const GuidPrefix_t &guidPrefix,
                                               const LocatorRelocation &relocation) {
  if (!isInitialized()) {
    return 0;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  int moved = 0;
  for (auto &proxy : m_proxies) {
    if (proxy.remoteReaderGuid.prefix == guidPrefix &&
        relocation.apply(proxy.remoteLocator, proxy.remoteReaderGuid.entityId)) {
      ++moved;
    }
  }
  if (moved > 0) {
    resetSendOptions(); // the multicast grouping compares unicast addresses
  }
  return moved;
}

bool rtps::Writer::relocateProxy(const Guid_t &guid, const LocatorIPv4 &locator) {
  if (!isInitialized() || !locator.isValid()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  for (auto &proxy : m_proxies) {
    if (proxy.remoteReaderGuid == guid && !isSameLocator(proxy.remoteLocator, locator)) {
      proxy.remoteLocator = locator;
      resetSendOptions();
      return true;
    }
  }
  return false;
}

bool rtps::Writer::hasProxy(const Guid_t &guid) {
  if (!isInitialized()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ReaderProxy &proxy) { return proxy.remoteReaderGuid == guid; };
  auto thunk = [](void *arg, const ReaderProxy &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_proxies.find(thunk, &isElementToFind) != nullptr;
}

bool rtps::Writer::hasProxyOfParticipant(const GuidPrefix_t &guidPrefix) {
  if (!isInitialized()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ReaderProxy &proxy) {
    return proxy.remoteReaderGuid.prefix == guidPrefix;
  };
  auto thunk = [](void *arg, const ReaderProxy &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_proxies.find(thunk, &isElementToFind) != nullptr;
}

bool rtps::Writer::hasAcknowledgedProxy(const Guid_t &guid) {
  if (!isInitialized()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ReaderProxy &proxy) {
    return proxy.remoteReaderGuid == guid && (!proxy.is_reliable || proxy.acknowledged);
  };
  auto thunk = [](void *arg, const ReaderProxy &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_proxies.find(thunk, &isElementToFind) != nullptr;
}

bool rtps::Writer::hasAcknowledgedProxyOfParticipant(const GuidPrefix_t &guidPrefix) {
  if (!isInitialized()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  auto isElementToFind = [&](const ReaderProxy &proxy) {
    return proxy.remoteReaderGuid.prefix == guidPrefix &&
           (!proxy.is_reliable || proxy.acknowledged);
  };
  auto thunk = [](void *arg, const ReaderProxy &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_proxies.find(thunk, &isElementToFind) != nullptr;
}

bool rtps::Writer::isBuiltinEndpoint() {
  return !(m_attributes.endpointGuid.entityId.entityKind ==
               EntityKind_t::USER_DEFINED_WRITER_WITHOUT_KEY ||
           m_attributes.endpointGuid.entityId.entityKind ==
               EntityKind_t::USER_DEFINED_WRITER_WITH_KEY);
}

bool rtps::Writer::isIrrelevant(ChangeKind_t kind) const {
  // Right now we only allow alive changes
  // return kind == ChangeKind_t::INVALID || (m_topicKind == TopicKind_t::NO_KEY
  // && kind != ChangeKind_t::ALIVE);
  return kind != ChangeKind_t::ALIVE;
}

bool rtps::Writer::isInitialized() { return m_is_initialized_; }

void rtps::Writer::setSEDPSequenceNumber(const SequenceNumber_t &sn) {
  m_sedp_sequence_number = sn;
}

const rtps::SequenceNumber_t &rtps::Writer::getSEDPSequenceNumber() {
  return m_sedp_sequence_number;
}

int rtps::Writer::dumpAllProxies(dumpProxyCallback target, void *arg) {
  if (target == nullptr) {
    return 0;
  }
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  int dump_count = 0;
  for (auto it = m_proxies.begin(); it != m_proxies.end(); ++it, ++dump_count) {
    target(this, *it, arg);
  }
  return dump_count;
}

uint32_t rtps::Writer::currentGeneration() { return m_generation_.load(); }

void rtps::Writer::onNewAckNackIfCurrent(uint32_t generation, const SubmessageAckNack &msg,
                                         const GuidPrefix_t &sourceGuidPrefix) {
  // Check generation AND initialization atomically with the dispatch: reset()
  // bumps m_generation_ under m_mutex, so a receive handler that captured the
  // generation (inside the participant's locked lookup) just before this
  // pooled slot was deleted either completes here against the still-intact
  // endpoint (reset() waits on m_mutex) or no-ops after the bump - it can
  // never mutate/retransmit the history of the NEXT endpoint in this slot.
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  if (generation != m_generation_.load() || !m_is_initialized_) {
    return;
  }
  onNewAckNack(msg, sourceGuidPrefix);
}

void rtps::Writer::progressIfCurrent(uint32_t generation) {
  // Check the generation AND initialization atomically with the send: reset()
  // bumps m_generation_ / clears m_is_initialized_ under m_mutex, so a job that
  // was accepted by the pool before this writer was deleted (and possibly reused
  // for another endpoint) no-ops here instead of sending on the wrong endpoint.
  // m_mutex is recursive, so the progress() override re-locking is harmless.
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  if (generation != m_generation_ || !m_is_initialized_) {
    return;
  }
  progress();
}
