#include <algorithm>
#include <chrono>
#include <mutex>
#include <rtps/entities/Reader.hpp>
#include <rtps/entities/StatefulReader.hpp>
#include <rtps/entities/StatelessReader.hpp>
#include <rtps/utils/Log.hpp>
#include <rtps/utils/printutils.hpp>
#include <thread>

using namespace rtps;

Reader::Reader()
    : espp::BaseComponent("RtpsReader", espp::Logger::Verbosity::WARN) {
  m_callbacks.fill({nullptr, nullptr, 0});
}

void Reader::executeCallbacks(const ReaderCacheChange &cacheChange) {
  // Snapshot the registrations under m_callback_mutex, then invoke UNLOCKED:
  // holding the mutex across the callbacks put it on every user/discovery
  // callback stack (the SPDP/SEDP handlers take the participant/SEDP mutexes,
  // and user handlers may create endpoints, i.e. register callbacks on other
  // readers), creating lock-order inversions against registerCallback().
  //
  // Each entry is REVALIDATED against the live table (by its unique,
  // never-reused identifier) immediately before its invocation: an earlier
  // callback in this very loop may have removed a later one and freed its arg
  // (removeCallback()'s drain rightly excludes the caller's own dispatch, so
  // it returns while this loop is still running) - invoking the stale snapshot
  // entry would be a use-after-free. Cross-thread removals are excluded by the
  // drain itself (they wait for this dispatch), so the unlocked window between
  // revalidation and invocation cannot see a concurrent removal complete.
  // Full teardown is prevented at the LIFECYCLE level: every engine invocation
  // path runs inside a generation-guarded dispatch (see the *IfCurrent
  // wrappers), and Reader::reset() retires the generation and drains in-flight
  // dispatches before a slot's callbacks are cleared or its owner torn down.
  decltype(m_callbacks) snapshot;
  {
    std::lock_guard<std::recursive_mutex> lock(m_callback_mutex);
    snapshot = m_callbacks;
  }
  for (unsigned int i = 0; i < snapshot.size(); i++) {
    if (snapshot[i].function == nullptr) {
      continue;
    }
    callbackFunction_t fn = nullptr;
    void *arg = nullptr;
    {
      std::lock_guard<std::recursive_mutex> lock(m_callback_mutex);
      for (unsigned int j = 0; j < m_callbacks.size(); j++) {
        if (m_callbacks[j].identifier == snapshot[i].identifier &&
            m_callbacks[j].function != nullptr) {
          fn = m_callbacks[j].function;
          arg = m_callbacks[j].arg;
          break;
        }
      }
    }
    if (fn != nullptr) {
      fn(arg, cacheChange);
    }
  }
}

bool Reader::initMutex() { return true; }

#ifdef RTPS_ENABLE_FRAGMENTATION
void Reader::newFragment(const Guid_t &writerGuid, const SequenceNumber_t &sn,
                         uint32_t fragmentStartingNum, uint16_t fragmentsInSubmessage,
                         uint16_t fragmentSize, uint32_t sampleSize, const uint8_t *fragData,
                         DataSize_t fragDataLen, const VendorId_t &sourceVendor) {
  if (fragmentSize == 0 || sampleSize == 0 || fragmentStartingNum == 0) {
    return;
  }
  if (sampleSize > Config::MAX_SAMPLE_SIZE) {
    logger_.warn("Dropping fragmented sample: sampleSize {} exceeds MAX_SAMPLE_SIZE {}",
                 static_cast<unsigned>(sampleSize), static_cast<unsigned>(Config::MAX_SAMPLE_SIZE));
    return;
  }
  // A user reader takes fragments from matched writers only, as newChange()
  // takes whole samples: the one reassembly slot below is evicted by any
  // sample that differs from the one in progress, so a stray DATA_FRAG naming
  // this reader (a writer it never matched) could evict a legitimate sample
  // mid-way and allocate sampleSize for nothing. The check holds the proxies
  // mutex across the reassembly below (lock order proxies -> reassembly, the
  // only nesting of the two; dropReassemblyIf() takes the reassembly mutex
  // alone, after removeProxy() has released the proxies mutex), so a removal
  // cannot slip between the check and the slot: it either runs first, and the
  // fragment is refused, or after, and drops the slot this call filled. The
  // builtin readers are exempt as in StatelessReader::newChange(). Two
  // MATCHED fragmenting writers on one reader still share the slot and evict
  // each other - a per-writer slot is out of scope here (see the interop
  // README). Regression test: pc/tests/rtps_frag_slot_isolation.cpp.
  std::vector<uint8_t> completedBuffer; // moved out on completion; owns the bytes
  bool haveCompleted = false;

  {
    std::lock_guard<std::recursive_mutex> proxies_lock(m_proxies_mutex);
    if (!isBuiltinEndpoint() && !isProxy(writerGuid)) {
      return;
    }
    std::lock_guard<std::mutex> lock(m_reassembly_mutex);

    // Start a fresh reassembly if this is a different sample (best-effort
    // eviction of any older incomplete one) or nothing is in flight.
    const bool sameSample =
        m_reassembly.active && m_reassembly.writerGuid == writerGuid && m_reassembly.sn == sn;
    if (!sameSample) {
      m_reassembly.active = true;
      m_reassembly.writerGuid = writerGuid;
      m_reassembly.sn = sn;
      m_reassembly.sampleSize = sampleSize;
      m_reassembly.fragmentSize = fragmentSize;
      m_reassembly.totalFragments = (sampleSize + fragmentSize - 1) / fragmentSize;
      m_reassembly.receivedFragments = 0;
      m_reassembly.buffer.assign(sampleSize, 0);
      m_reassembly.received.assign(m_reassembly.totalFragments, false);
    } else if (m_reassembly.sampleSize != sampleSize || m_reassembly.fragmentSize != fragmentSize) {
      // Inconsistent metadata within one SN: drop and reset.
      m_reassembly.active = false;
      return;
    }

    // Copy the fragment payload at its byte offset. fragmentsInSubmessage packed
    // fragments are contiguous, so a single memcpy covers them all.
    const uint64_t offset =
        static_cast<uint64_t>(fragmentStartingNum - 1) * m_reassembly.fragmentSize;
    if (offset >= sampleSize) {
      return; // out-of-range fragment; ignore
    }
    // A submessage may pack several contiguous fragments (fragmentsInSubmessage).
    // Require the serialized data to actually contain all advertised fragments
    // before copying or marking them received - otherwise a short DATA_FRAG could
    // mark missing ranges complete and deliver zero-filled bytes. The expected
    // length is fragmentSize per fragment, except the sample's final fragment
    // ends at sampleSize; fragDataLen may be LARGER (trailing 4-byte alignment
    // padding, which FastDDS adds) but must not be smaller.
    if (fragmentsInSubmessage == 0) {
      return; // must advertise at least one fragment
    }
    const uint64_t expected =
        std::min<uint64_t>(static_cast<uint64_t>(fragmentsInSubmessage) * m_reassembly.fragmentSize,
                           sampleSize - offset);
    if (fragDataLen < expected) {
      return; // short / malformed submessage; do not mark ranges complete
    }
    if (expected > 0 && fragData != nullptr) {
      std::memcpy(m_reassembly.buffer.data() + offset, fragData, expected);
    }
    for (uint16_t k = 0; k < fragmentsInSubmessage; ++k) {
      const uint32_t idx = fragmentStartingNum - 1 + k;
      if (idx < m_reassembly.totalFragments && !m_reassembly.received[idx]) {
        m_reassembly.received[idx] = true;
        ++m_reassembly.receivedFragments;
      }
    }

    if (m_reassembly.receivedFragments >= m_reassembly.totalFragments) {
      // Sample complete: move the assembled buffer out and deliver it AFTER
      // releasing the reassembly lock (the callback runs synchronously and must
      // not be invoked under this lock).
      completedBuffer = std::move(m_reassembly.buffer);
      haveCompleted = true;
      m_reassembly.active = false;
    }
  }

  if (haveCompleted) {
    Guid_t guid = writerGuid;
    ReaderCacheChange completed{ChangeKind_t::ALIVE,
                                guid,
                                sn,
                                completedBuffer.data(),
                                static_cast<DataSize_t>(completedBuffer.size()),
                                /*hasRelatedSampleIdentity=*/false,
                                rpc::SampleIdentity{},
                                sourceVendor};
    newChange(completed);
  }
}
#endif

#ifdef RTPS_ENABLE_FRAGMENTATION
bool Reader::missingFragments(const Guid_t &writerGuid, SequenceNumber_t &sn,
                              FragmentNumberSet &missing) {
  std::lock_guard<std::mutex> lock(m_reassembly_mutex);
  if (!m_reassembly.active || !(m_reassembly.writerGuid == writerGuid) ||
      m_reassembly.receivedFragments >= m_reassembly.totalFragments) {
    return false;
  }
  uint32_t first = 0;
  while (first < m_reassembly.totalFragments && m_reassembly.received[first]) {
    ++first;
  }
  if (first >= m_reassembly.totalFragments) {
    return false;
  }
  sn = m_reassembly.sn;
  missing = FragmentNumberSet{};
  missing.base = first + 1; // fragment numbers are 1-based
  const uint32_t span = std::min(m_reassembly.totalFragments - first, kMaxNackFrags);
  missing.numBits = span;
  for (uint32_t bit = 0; bit < span; ++bit) {
    if (!m_reassembly.received[first + bit]) {
      missing.set(bit);
    }
  }
  return true;
}
#endif

void Reader::reset() {
  // Retire this pooled slot's generation FIRST: any receive dispatch that
  // captured the old generation at lookup but has not yet passed its guarded
  // check will now no-op (see the *IfCurrent wrappers). Then wait - WITHOUT
  // holding the reader mutexes, which an in-flight dispatch needs to finish -
  // for dispatches that passed their check before the bump: they run against
  // the still-intact endpoint and must complete before its state is torn down
  // (and before the slot can be reused for another endpoint). The drain is
  // self-aware: removal initiated from within this reader's own callback does
  // not wait on itself (see drainDispatchesForTeardown()).
  ++m_generation_;
  drainDispatchesForTeardown();

  std::lock_guard<std::recursive_mutex> lock1(m_proxies_mutex);
  std::lock_guard<std::recursive_mutex> lock2(m_callback_mutex);

  m_proxies.clear();
  for (unsigned int i = 0; i < m_callbacks.size(); i++) {
    m_callbacks[i].function = nullptr;
    m_callbacks[i].arg = nullptr;
  }

  m_callback_count = 0;
  m_is_initialized_ = false;
}

namespace {
// The reader whose guarded dispatch is running on THIS thread (nullptr when
// none). Lets the teardown drains below recognize their OWN dispatch: a
// callback may legally initiate removal of its own reader (previously
// reentrant via the recursive callback mutex), and unconditionally waiting for
// the dispatch count to reach zero would then deadlock on the caller's own
// count. Engine dispatches never nest across readers on one thread (delivery
// is serialized per reader and callbacks do not synchronously drive another
// reader's dispatch), so a single pointer suffices.
thread_local const void *t_dispatching_reader = nullptr;

// Counts a guarded receive dispatch in/out of the reader (RAII so an early
// return cannot leak the count and wedge the teardown drains).
struct DispatchGuard {
  explicit DispatchGuard(std::atomic<int> &count, const void *reader)
      : count_(count)
      , prev_(t_dispatching_reader) {
    count_.fetch_add(1);
    t_dispatching_reader = reader;
  }
  ~DispatchGuard() {
    t_dispatching_reader = prev_;
    count_.fetch_sub(1);
  }
  std::atomic<int> &count_;
  const void *prev_;
};
} // namespace

void Reader::drainDispatchesForTeardown() {
  // Wait for in-flight guarded dispatches on OTHER threads. If this thread is
  // itself inside this reader's dispatch (removal initiated from the callback),
  // its own count is excluded - the callback cannot return until the removal
  // does, so waiting for it would deadlock; it runs against still-intact state
  // and unwinds through the snapshot-invoking executeCallbacks() safely.
  const int self = (t_dispatching_reader == this) ? 1 : 0;
  while (m_active_dispatches_.load() > self) {
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
}

void Reader::newChangeIfCurrent(uint32_t generation, const ReaderCacheChange &cacheChange) {
  DispatchGuard guard(m_active_dispatches_, this);
  if (generation != m_generation_.load()) {
    return; // slot deleted (and possibly reused) since the lookup
  }
  newChange(cacheChange);
}

bool Reader::onNewHeartbeatIfCurrent(uint32_t generation, const SubmessageHeartbeat &msg,
                                     const GuidPrefix_t &remotePrefix) {
  DispatchGuard guard(m_active_dispatches_, this);
  if (generation != m_generation_.load()) {
    return false;
  }
  return onNewHeartbeat(msg, remotePrefix);
}

bool Reader::onNewGapIfCurrent(uint32_t generation, const SubmessageGap &msg,
                               const GuidPrefix_t &remotePrefix) {
  DispatchGuard guard(m_active_dispatches_, this);
  if (generation != m_generation_.load()) {
    return false;
  }
  return onNewGapMessage(msg, remotePrefix);
}

#ifdef RTPS_ENABLE_FRAGMENTATION
void Reader::newFragmentIfCurrent(uint32_t generation, const Guid_t &writerGuid,
                                  const SequenceNumber_t &sn, uint32_t fragmentStartingNum,
                                  uint16_t fragmentsInSubmessage, uint16_t fragmentSize,
                                  uint32_t sampleSize, const uint8_t *fragData,
                                  DataSize_t fragDataLen, const VendorId_t &sourceVendor) {
  DispatchGuard guard(m_active_dispatches_, this);
  if (generation != m_generation_.load()) {
    return;
  }
  newFragment(writerGuid, sn, fragmentStartingNum, fragmentsInSubmessage, fragmentSize, sampleSize,
              fragData, fragDataLen, sourceVendor);
}
#endif

bool Reader::isProxy(const Guid_t &guid) {
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  for (const auto &proxy : m_proxies) {
    if (proxy.remoteWriterGuid.operator==(guid)) {
      return true;
    }
  }
  return false;
}

WriterProxy *Reader::getProxy(Guid_t guid) {
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  auto isElementToFind = [&](const WriterProxy &proxy) { return proxy.remoteWriterGuid == guid; };
  auto thunk = [](void *arg, const WriterProxy &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_proxies.find(thunk, &isElementToFind);
}

Reader::callbackIdentifier_t Reader::registerCallback(Reader::callbackFunction_t cb, void *arg) {
  std::lock_guard<std::recursive_mutex> lock(m_callback_mutex);
  if (m_callback_count == m_callbacks.size() || cb == nullptr) {
    return false;
  }

  for (unsigned int i = 0; i < m_callbacks.size(); i++) {
    if (m_callbacks[i].function == nullptr) {
      m_callbacks[i].function = cb;
      m_callbacks[i].arg = arg;
      m_callbacks[i].identifier = m_callback_identifier++;
      m_callback_count++;
      return m_callbacks[i].identifier;
    }
  }

  return 0;
}

uint32_t Reader::getProxiesCount() {
  // m_proxies is mutated by the SEDP workers (addNewMatchedWriter / removal);
  // ServiceClient::wait_for_server() polls this from the caller's thread, so it
  // takes the same lock as dumpAllProxies() (TSan: MemoryPool::add vs
  // getNumElements).
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  return m_proxies.getNumElements();
}

bool Reader::removeCallback(Reader::callbackIdentifier_t identifier) {
  bool removed = false;
  {
    std::lock_guard<std::recursive_mutex> lock(m_callback_mutex);
    for (unsigned int i = 0; i < m_callbacks.size(); i++) {
      if (m_callbacks[i].identifier == identifier) {
        m_callbacks[i].function = nullptr;
        m_callbacks[i].arg = nullptr;
        m_callback_count--;
        removed = true;
        break;
      }
    }
  }
  if (removed) {
    // Removal-completion guarantee: executeCallbacks() snapshots the
    // registration array and invokes UNLOCKED, so a snapshot taken before the
    // clear above can still hold this registration. Every such invocation runs
    // inside a guarded dispatch (m_active_dispatches_), so draining it here
    // guarantees that when removeCallback() returns, no OTHER thread is (or
    // will be) running a callback taken from a pre-removal snapshot - the
    // caller may then free the registration's arg. Dispatches that snapshot
    // after the clear no longer contain it. The drain is self-aware: a
    // callback removing ITSELF (or its reader) does not wait on its own
    // dispatch - previously reentrant via the recursive callback mutex, and
    // by definition that callback's invocation is already past.
    drainDispatchesForTeardown();
  }
  return removed;
}

uint8_t Reader::getNumCallbacks() { return m_callback_count; }

void Reader::removeAllProxiesOfParticipant(const GuidPrefix_t &guidPrefix) {
  {
    std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
    auto isElementToRemove = [&](const WriterProxy &proxy) {
      return proxy.remoteWriterGuid.prefix == guidPrefix;
    };
    auto thunk = [](void *arg, const WriterProxy &value) {
      return (*static_cast<decltype(isElementToRemove) *>(arg))(value);
    };

    m_proxies.remove(thunk, &isElementToRemove);
  }
#ifdef RTPS_ENABLE_FRAGMENTATION
  dropReassemblyIf([&](const Guid_t &writer) { return writer.prefix == guidPrefix; });
#endif
}

void Reader::changeIdentity(const GuidPrefix_t &prefix, const Ip4AddressBytes &address) {
  // m_attributes is read on the receive path (gated off while the Domain
  // changes identity) and by the ACKNACK senders, under m_proxies_mutex.
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  m_attributes.endpointGuid.prefix = prefix;
  rtps::moveOwnLocator(m_attributes.unicastLocator, address);
}

int Reader::relocateProxiesOfParticipant(const GuidPrefix_t &guidPrefix,
                                         const LocatorRelocation &relocation) {
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  int moved = 0;
  for (auto &proxy : m_proxies) {
    if (proxy.remoteWriterGuid.prefix == guidPrefix &&
        relocation.apply(proxy.remoteLocator, proxy.remoteWriterGuid.entityId)) {
      ++moved;
    }
  }
  return moved;
}

bool Reader::relocateProxy(const Guid_t &guid, const LocatorIPv4 &locator) {
  if (!locator.isValid()) {
    return false;
  }
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  for (auto &proxy : m_proxies) {
    if (proxy.remoteWriterGuid == guid && !isSameLocator(proxy.remoteLocator, locator)) {
      proxy.remoteLocator = locator;
      return true;
    }
  }
  return false;
}

bool Reader::isBuiltinEndpoint() const {
  const auto kind = m_attributes.endpointGuid.entityId.entityKind;
  return !(kind == EntityKind_t::USER_DEFINED_READER_WITHOUT_KEY ||
           kind == EntityKind_t::USER_DEFINED_READER_WITH_KEY);
}

bool Reader::hasProxyOfParticipant(const GuidPrefix_t &guidPrefix) {
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  auto isElementToFind = [&](const WriterProxy &proxy) {
    return proxy.remoteWriterGuid.prefix == guidPrefix;
  };
  auto thunk = [](void *arg, const WriterProxy &value) {
    return (*static_cast<decltype(isElementToFind) *>(arg))(value);
  };
  return m_proxies.find(thunk, &isElementToFind) != nullptr;
}

bool Reader::removeProxy(const Guid_t &guid) {
  bool removed = false;
  {
    std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
    auto isElementToRemove = [&](const WriterProxy &proxy) {
      return proxy.remoteWriterGuid == guid;
    };
    auto thunk = [](void *arg, const WriterProxy &value) {
      return (*static_cast<decltype(isElementToRemove) *>(arg))(value);
    };
    removed = m_proxies.remove(thunk, &isElementToRemove);
  }
#ifdef RTPS_ENABLE_FRAGMENTATION
  if (removed) {
    dropReassemblyIf([&](const Guid_t &writer) { return writer == guid; });
  }
#endif
  return removed;
}

#ifdef RTPS_ENABLE_FRAGMENTATION
// A sample under reassembly from a writer that is no longer matched can never
// complete (a user reader takes fragments from matched writers only, and the
// writer is gone): give its buffer back now rather than when the next
// fragmented sample evicts it - which, for the last publisher of a departing
// peer, is never. The proxies mutex is NOT held here: the callers release it
// first, and newFragment() is the one place that nests the two (proxies ->
// reassembly), so nothing ever takes them reversed.
void Reader::dropReassemblyIf(const std::function<bool(const Guid_t &)> &writer_matches) {
  std::lock_guard<std::mutex> lock(m_reassembly_mutex);
  if (m_reassembly.active && writer_matches(m_reassembly.writerGuid)) {
    m_reassembly.active = false;
    std::vector<uint8_t>().swap(m_reassembly.buffer);
    std::vector<bool>().swap(m_reassembly.received);
  }
}

bool Reader::hasSampleUnderReassembly() {
  std::lock_guard<std::mutex> lock(m_reassembly_mutex);
  return m_reassembly.active;
}
#endif

bool Reader::addNewMatchedWriter(const WriterProxy &newProxy) {
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
#if (SFR_VERBOSE || SLR_VERBOSE) && RTPS_GLOBAL_VERBOSE
  SFR_LOG("New writer added with id: ");
  printGuid(newProxy.remoteWriterGuid);
#endif
  return m_proxies.add(newProxy);
}

void rtps::Reader::setSEDPSequenceNumber(const SequenceNumber_t &sn) {
  m_sedp_sequence_number = sn;
}
const rtps::SequenceNumber_t &rtps::Reader::getSEDPSequenceNumber() {
  return m_sedp_sequence_number;
}

int rtps::Reader::dumpAllProxies(dumpProxyCallback target, void *arg) {
  if (target == nullptr) {
    return 0;
  }
  std::lock_guard<std::recursive_mutex> lock(m_proxies_mutex);
  int dump_count = 0;
  for (auto it = m_proxies.begin(); it != m_proxies.end(); ++it, ++dump_count) {
    target(this, *it, arg);
  }
  return dump_count;
}

bool rtps::Reader::sendPreemptiveAckNack(const WriterProxy &writer) { return true; }
