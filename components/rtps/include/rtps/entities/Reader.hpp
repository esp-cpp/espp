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

#ifndef RTPS_READER_H
#define RTPS_READER_H

#include "base_component.hpp"
#include "rtps/common/types.hpp"
#include "rtps/config.hpp"
#include "rtps/discovery/LocatorRelocation.hpp"
#include "rtps/discovery/TopicData.hpp"
#include "rtps/entities/WriterProxy.hpp"
#include "rtps/rpc/sample_identity.hpp"
#include "rtps/storages/MemoryPool.hpp"
#include <atomic>
#include <cstring>
#include <mutex>
#ifdef RTPS_ENABLE_FRAGMENTATION
#include <functional>
#include <vector>
#endif

namespace rtps {

struct SubmessageHeartbeat;
struct SubmessageGap;

class ReaderCacheChange {
private:
  const uint8_t *data;

public:
  const ChangeKind_t kind;
  const DataSize_t size;
  const Guid_t writerGuid;
  const SequenceNumber_t sn;
  // ROS 2 request/reply correlation: when the DATA carried a
  // related_sample_identity inline QoS (PID 0x0083 / 0x800f), it is surfaced here
  // so a service endpoint can correlate. Zero-cost for plain pub/sub (the flag
  // stays false). See rpc/sample_identity.hpp.
  const bool hasRelatedSampleIdentity;
  const rpc::SampleIdentity relatedSampleIdentity;
  // Vendor id from the RTPS header of the message that carried this DATA (or
  // the fragments of it). A service endpoint uses it to tell how the peer
  // correlates requests with replies: rmw_cyclonedds_cpp puts a header in the
  // payload instead of the inline QoS above (see rpc/cyclonedds_request_header.hpp).
  const VendorId_t sourceVendor;
  // The instance this change is about, when the DATA carried a PID_KEY_HASH
  // inline QoS (RTPS 2.5 9.6.3.8). A peer disposing a discovery instance (an
  // endpoint or participant going away) names it here, with `kind` set from
  // PID_STATUS_INFO (9.6.3.9) and usually no payload at all. The discovery
  // agents delete the matching proxy from it; for a keyless user topic it is
  // never set.
  const bool hasKeyHash;
  const Guid_t keyHash;

  ReaderCacheChange(ChangeKind_t kind, Guid_t &writerGuid, SequenceNumber_t sn, const uint8_t *data,
                    DataSize_t size, bool hasRelatedSampleIdentity = false,
                    const rpc::SampleIdentity &relatedSampleIdentity = {},
                    const VendorId_t &sourceVendor = VENDOR_UNKNOWN, bool hasKeyHash = false,
                    const Guid_t &keyHash = GUID_UNKNOWN)
      : data(data)
      , kind(kind)
      , size(size)
      , writerGuid(writerGuid)
      , sn(sn)
      , hasRelatedSampleIdentity(hasRelatedSampleIdentity)
      , relatedSampleIdentity(relatedSampleIdentity)
      , sourceVendor(sourceVendor)
      , hasKeyHash(hasKeyHash)
      , keyHash(keyHash){};

  ~ReaderCacheChange() = default; // No need to free data. It's not owned by this object
  // Not allowed because this class doesn't own the ptr and the user isn't
  // allowed to use it outside the Scope of the callback
  ReaderCacheChange(const ReaderCacheChange &other) = delete;
  ReaderCacheChange(ReaderCacheChange &&other) = delete;
  ReaderCacheChange &operator=(const ReaderCacheChange &other) = delete;
  ReaderCacheChange &operator=(ReaderCacheChange &&other) = delete;

  bool copyInto(uint8_t *buffer, DataSize_t destSize) const {
    if (destSize < size) {
      return false;
    } else {
      memcpy(buffer, data, size);
      return true;
    }
  }

  const uint8_t *getData() const { return data; }

  DataSize_t getDataSize() const { return size; }
};

typedef void (*ddsReaderCallback_fp)(void *callee, const ReaderCacheChange &cacheChange);

class Reader : public espp::BaseComponent {
public:
  using callbackFunction_t = void (*)(void *, const ReaderCacheChange &);
  using callbackIdentifier_t = uint32_t;

  TopicData m_attributes;
  virtual void newChange(const ReaderCacheChange &cacheChange) = 0;
  virtual callbackIdentifier_t registerCallback(callbackFunction_t cb, void *arg);
  virtual bool removeCallback(callbackIdentifier_t identifier);
  uint8_t getNumCallbacks();

  virtual bool onNewHeartbeat(const SubmessageHeartbeat &msg, const GuidPrefix_t &remotePrefix) = 0;
  virtual bool onNewGapMessage(const SubmessageGap &msg, const GuidPrefix_t &remotePrefix) = 0;
  virtual bool addNewMatchedWriter(const WriterProxy &newProxy) = 0;
  virtual bool removeProxy(const Guid_t &guid);
  virtual void removeAllProxiesOfParticipant(const GuidPrefix_t &guidPrefix);
  /// Domain::changeLocalAddress(): this reader's participant takes the GUID
  /// prefix `prefix` and the address `address` (into the reader's unicast
  /// locator, keeping its port). Its proxies of remote writers were removed
  /// with their participants before.
  void changeIdentity(const GuidPrefix_t &prefix, const Ip4AddressBytes &address);
  /// Points the matched writers of the remote participant `guidPrefix` at the
  /// locators it now announces (see LocatorRelocation). Returns how many moved.
  int relocateProxiesOfParticipant(const GuidPrefix_t &guidPrefix,
                                   const LocatorRelocation &relocation);
  /// Points the matched remote writer `guid` at `locator` (its SEDP
  /// re-announcement named another one). Returns true when it moved.
  bool relocateProxy(const Guid_t &guid, const LocatorIPv4 &locator);
  /// Whether a matched remote writer belongs to the participant with this prefix.
  bool hasProxyOfParticipant(const GuidPrefix_t &guidPrefix);
  /// Whether this is one of the builtin discovery readers (not a user reader).
  bool isBuiltinEndpoint() const;
  bool isInitialized() const { return m_is_initialized_; }
  virtual void reset();
  bool isProxy(const Guid_t &guid);
  WriterProxy *getProxy(Guid_t guid);
  uint32_t getProxiesCount();

  void setSEDPSequenceNumber(const SequenceNumber_t &sn);
  const SequenceNumber_t &getSEDPSequenceNumber();

  using dumpProxyCallback = void (*)(const Reader *reader, const WriterProxy &, void *arg);

  int dumpAllProxies(dumpProxyCallback target, void *arg);

  virtual bool sendPreemptiveAckNack(const WriterProxy &writer);

  /// Pooled-slot reuse generation, captured by the receive path inside the
  /// participant's locked endpoint lookup (see Participant::getReader(id,
  /// generation_out)) and re-checked by the *IfCurrent dispatch wrappers below.
  uint32_t generation() const { return m_generation_.load(); }
  /// Guarded dispatch for the receive path: runs the corresponding virtual only
  /// if `generation` still matches. Together with reset() - which bumps the
  /// generation FIRST and then waits for in-flight guarded dispatches to drain
  /// (before any state is torn down) - this closes the window where a receive
  /// worker that already resolved this pooled Reader* dispatches into a
  /// deleted endpoint or into the NEXT endpoint reusing the slot (which would
  /// deliver an old topic's payload to the new callback).
  void newChangeIfCurrent(uint32_t generation, const ReaderCacheChange &cacheChange);
  bool onNewHeartbeatIfCurrent(uint32_t generation, const SubmessageHeartbeat &msg,
                               const GuidPrefix_t &remotePrefix);
  bool onNewGapIfCurrent(uint32_t generation, const SubmessageGap &msg,
                         const GuidPrefix_t &remotePrefix);
#ifdef RTPS_ENABLE_FRAGMENTATION
  void newFragmentIfCurrent(uint32_t generation, const Guid_t &writerGuid,
                            const SequenceNumber_t &sn, uint32_t fragmentStartingNum,
                            uint16_t fragmentsInSubmessage, uint16_t fragmentSize,
                            uint32_t sampleSize, const uint8_t *fragData, DataSize_t fragDataLen,
                            const VendorId_t &sourceVendor = VENDOR_UNKNOWN);
#endif

#ifdef RTPS_ENABLE_FRAGMENTATION
  /// Accumulate one DATA_FRAG fragment (best-effort reassembly). When all
  /// fragments of the sample identified by (writerGuid, sn) have arrived, the
  /// completed sample is delivered through the normal newChange() path (same as
  /// a single DATA). A newer sample evicts an older incomplete one; samples
  /// larger than Config::MAX_SAMPLE_SIZE are refused. Thread-safe. The
  /// completed change reports `sourceVendor` as the sender's vendor id.
  void newFragment(const Guid_t &writerGuid, const SequenceNumber_t &sn,
                   uint32_t fragmentStartingNum, uint16_t fragmentsInSubmessage,
                   uint16_t fragmentSize, uint32_t sampleSize, const uint8_t *fragData,
                   DataSize_t fragDataLen, const VendorId_t &sourceVendor = VENDOR_UNKNOWN);
  /// Fragment numbers a NACK_FRAG asks for at most (each is resent at once, as
  /// an ACKNACK's sequence numbers are; see WriterProxy::kMaxNackSns).
  static constexpr uint32_t kMaxNackFrags = 64;
  /// Whether a sample of `writerGuid` is under reassembly with fragments
  /// missing: its sequence number and, from the first missing fragment on, up
  /// to kMaxNackFrags of them as a NACK_FRAG's set. Thread-safe.
  bool missingFragments(const Guid_t &writerGuid, SequenceNumber_t &sn, FragmentNumberSet &missing);
#endif

protected:
  void executeCallbacks(const ReaderCacheChange &cacheChange);
  bool initMutex();

  SequenceNumber_t m_sedp_sequence_number;

  // Atomic: written by init()/reset() on the app thread and read as the
  // unlocked fast-path guard in newChange()/onNewHeartbeat() on the receive
  // workers. The seq_cst store in init() also publishes the preceding member
  // writes to a worker that observes initialized == true.
  std::atomic<bool> m_is_initialized_{false};
  Reader();
  virtual ~Reader() = default;
  MemoryPool<WriterProxy, Config::NUM_WRITER_PROXIES_PER_READER> m_proxies;

  callbackIdentifier_t m_callback_identifier = 1;

  // Atomic: mutated by registerCallback()/removeCallback() (app threads) and
  // read as newChange()'s unlocked fast-path guard on the receive workers.
  std::atomic<uint8_t> m_callback_count{0};

  //! Wait for in-flight guarded dispatches on OTHER threads (a dispatch on the
  //! calling thread is excluded so a callback can initiate its own reader's
  //! removal without deadlocking). Used by reset() and removeCallback().
  void drainDispatchesForTeardown();

  // Pooled-slot reuse guard for the receive path (see the *IfCurrent wrappers).
  // reset() bumps m_generation_ FIRST, then spins (lock-free, before taking any
  // reader mutex) until m_active_dispatches_ drains: a dispatch that passed its
  // generation check before the bump completes against the still-intact
  // endpoint; one that checks after no-ops. The spin must not hold the reader
  // mutexes - an in-flight dispatch needs them to finish.
  std::atomic<uint32_t> m_generation_{0};
  std::atomic<int> m_active_dispatches_{0};
  using callbackElement_t = struct {
    callbackFunction_t function;
    void *arg;
    callbackIdentifier_t identifier;
  };

  std::array<callbackElement_t, Config::MAX_NUM_READER_CALLBACKS> m_callbacks;

  // Guards manipulation of the proxies array
  std::recursive_mutex m_proxies_mutex;

  // Guards manipulation of callback array
  std::recursive_mutex m_callback_mutex;

#ifdef RTPS_ENABLE_FRAGMENTATION
  // Single best-effort reassembly slot: accumulates the fragments of one sample
  // at a time (a newer sample or different writer evicts an older incomplete
  // one). Bounded by Config::MAX_SAMPLE_SIZE.
  struct Reassembly {
    bool active = false;
    Guid_t writerGuid{};
    SequenceNumber_t sn{};
    uint32_t sampleSize = 0;
    uint16_t fragmentSize = 0;
    uint32_t totalFragments = 0;
    uint32_t receivedFragments = 0;
    std::vector<uint8_t> buffer;
    std::vector<bool> received;
  };
  Reassembly m_reassembly;
  std::mutex m_reassembly_mutex;
  /// Abandons the sample under reassembly when its writer satisfies the
  /// predicate (that writer was unmatched: it can never complete).
  void dropReassemblyIf(const std::function<bool(const Guid_t &)> &writer_matches);

public:
  /// Whether a fragmented sample is being reassembled right now (diagnostics
  /// and tests).
  bool hasSampleUnderReassembly();

private:
#endif
};
} // namespace rtps

#endif // RTPS_READER_H
