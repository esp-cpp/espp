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

#include "rtps/messages/MessageReceiver.hpp"
#include <rtps/entities/Participant.hpp>

#include "rtps/entities/Reader.hpp"
#include "rtps/entities/Writer.hpp"
#include "rtps/messages/MessageTypes.hpp"
#include "rtps/utils/Log.hpp"

#include <cstring>

using rtps::MessageReceiver;

#if RECV_VERBOSE && RTPS_GLOBAL_VERBOSE
#include "rtps/utils/printutils.hpp"
#define RECV_LOG(...) logger_.warn(__VA_ARGS__)
#else
#define RECV_LOG(...)                                                                              \
  do {                                                                                             \
  } while (0)
#endif

MessageReceiver::MessageReceiver(Participant *part)
    : espp::BaseComponent("RtpsMessageReceiver", espp::Logger::Verbosity::WARN)
    , mp_part(part) {}

bool MessageReceiver::processMessage(const uint8_t *data, DataSize_t size) {
  rtps::MessageSourceState sourceState;
  MessageProcessingInfo msgInfo(data, size);

  if (!processHeader(msgInfo, sourceState)) {
    return false;
  }
  SubmessageHeader submsgHeader;
  while (msgInfo.nextPos < msgInfo.size) {
    if (!deserializeMessage(msgInfo, submsgHeader)) {
      return false;
    }
    processSubmessage(msgInfo, submsgHeader, sourceState);
  }

  return true;
}

bool MessageReceiver::processHeader(MessageProcessingInfo &msgInfo,
                                    rtps::MessageSourceState &sourceState) {
  Header header;
  if (!deserializeMessage(msgInfo, header)) {
    return false;
  }

  if (header.guidPrefix.id == mp_part->m_guidPrefix.id) {
    RECV_LOG("[MessageReceiver]: Received own message.");
    return false; // Don't process our own packet
  }
  if (mp_part->m_hasPreviousIncarnation &&
      header.guidPrefix.id == mp_part->m_previousIncarnationPrefix.id) {
    // Our own previous identity (Domain::changeLocalAddress(), or the previous
    // boot): a datagram of it still on its way back to us over multicast
    // loopback must not be "discovered" as a remote participant.
    return false;
  }

  if (header.protocolName != RTPS_PROTOCOL_NAME ||
      header.protocolVersion.major != PROTOCOLVERSION.major) {
    return false;
  }

  sourceState.sourceGuidPrefix = header.guidPrefix;
  sourceState.sourceVendor = header.vendorId;
  sourceState.sourceVersion = header.protocolVersion;

  msgInfo.nextPos += Header::getRawSize();
  return true;
}

bool MessageReceiver::processSubmessage(MessageProcessingInfo &msgInfo,
                                        const SubmessageHeader &submsgHeader,
                                        const rtps::MessageSourceState &sourceState) {
  bool success = false;

  switch (submsgHeader.submessageId) {
  case SubmessageKind::ACKNACK:
    RECV_LOG("Processing AckNack submessage");
    success = processAckNackSubmessage(msgInfo, sourceState);
    break;
  case SubmessageKind::DATA:
    RECV_LOG("Processing Data submessage");
    success = processDataSubmessage(msgInfo, submsgHeader, sourceState);
    break;
#ifdef RTPS_ENABLE_FRAGMENTATION
  case SubmessageKind::DATA_FRAG:
    RECV_LOG("Processing DataFrag submessage");
    success = processDataFragSubmessage(msgInfo, submsgHeader, sourceState);
    break;
#endif
  case SubmessageKind::HEARTBEAT:
    RECV_LOG("Processing Heartbeat submessage");
    success = processHeartbeatSubmessage(msgInfo, sourceState);
    break;
  case SubmessageKind::INFO_DST:
    RECV_LOG("Info_DST submessage not relevant.");
    success = true; // Not relevant
    break;
  case SubmessageKind::GAP:
    RECV_LOG("Processing GAP submessage");
    success = processGapSubmessage(msgInfo, sourceState);
    break;
  case SubmessageKind::INFO_TS:
    RECV_LOG("Info_TS submessage not relevant.");
    success = true; // Not relevant now
    break;
  default:
    RECV_LOG("Submessage of type {} currently not supported. Skipping..",
             static_cast<uint8_t>(submsgHeader.submessageId));
    success = false;
  }
  msgInfo.nextPos += submsgHeader.octetsToNextHeader + SubmessageHeader::getRawSize();
  return success;
}

bool MessageReceiver::processDataSubmessage(MessageProcessingInfo &msgInfo,
                                            const SubmessageHeader &submsgHeader,
                                            const rtps::MessageSourceState &sourceState) {
  SubmessageData dataSubmsg;
  if (!deserializeMessage(msgInfo, dataSubmsg)) {
    return false;
  }

  const uint8_t *submessageStart = msgInfo.getPointerToCurrentPos();
  const uint8_t *submessageEnd =
      submessageStart + SubmessageHeader::getRawSize() + submsgHeader.octetsToNextHeader;
  const uint16_t submessageBodyOffset =
      static_cast<uint16_t>(sizeof(dataSubmsg.extraFlags) + sizeof(dataSubmsg.octetsToInlineQos) +
                            dataSubmsg.octetsToInlineQos);
  const uint8_t *serializedData =
      submessageStart + SubmessageHeader::getRawSize() + submessageBodyOffset;

  if (serializedData > submessageEnd) {
    return false;
  }

  // ROS 2 service correlation: capture a related_sample_identity inline QoS if
  // present (PID 0x0083 or the eProsima legacy 0x800f, both a 24-byte
  // SampleIdentity). Plain pub/sub leaves this unset.
  bool hasRelatedSampleIdentity = false;
  rpc::SampleIdentity relatedSampleIdentity{};
  // Discovery disposes: a peer that deletes an endpoint or leaves the domain
  // writes a DATA whose inline QoS carries PID_STATUS_INFO (the change kind,
  // RTPS 2.5 9.6.3.9) and PID_KEY_HASH (the instance, 9.6.3.8), and usually no
  // payload. Fast DDS, Cyclone DDS and this engine all do (SEDPAgent::
  // announceEndpointDeletion). They are taken from the inline QoS here, where
  // they live; the payload parser (TopicData::readFromBuffer) never sees the
  // inline QoS. Before this every dispose was dropped and a deleted remote
  // endpoint stayed matched until its participant's lease ran out.
  // Regression test: pc/tests/rtps_sedp_inline_qos_dispose.cpp.
  ChangeKind_t changeKind = ChangeKind_t::ALIVE;
  bool hasKeyHash = false;
  Guid_t keyHash = GUID_UNKNOWN;

  if ((submsgHeader.flags & FLAG_INLINE_QOS) != 0) {
    const uint8_t *cursor = serializedData;
    bool foundSentinel = false;

    while ((cursor + sizeof(uint16_t) + sizeof(uint16_t)) <= submessageEnd) {
      uint16_t pid = 0;
      uint16_t length = 0;
      memcpy(&pid, cursor, sizeof(pid));
      cursor += sizeof(pid);
      memcpy(&length, cursor, sizeof(length));
      cursor += sizeof(length);

      if (pid == SMElement::PID_SENTINEL) {
        foundSentinel = true;
        serializedData = cursor;
        break;
      }

      if (cursor + length > submessageEnd) {
        return false;
      }

      if ((pid == rpc::PID_RELATED_SAMPLE_IDENTITY ||
           pid == rpc::PID_CUSTOM_RELATED_SAMPLE_IDENTITY) &&
          length >= rpc::SAMPLE_IDENTITY_CDR_SIZE && !hasRelatedSampleIdentity) {
        // 24-byte value: Guid_t (prefix 12 + entityKey 3 + entityKind 1) then
        // SequenceNumber_t (high int32, low uint32), all little-endian.
        Guid_t g{};
        memcpy(g.prefix.id.data(), cursor, g.prefix.id.size());
        memcpy(g.entityId.entityKey.data(), cursor + 12, g.entityId.entityKey.size());
        memcpy(&g.entityId.entityKind, cursor + 15, sizeof(EntityKind_t));
        SequenceNumber_t seq{};
        memcpy(&seq.high, cursor + 16, sizeof(seq.high));
        memcpy(&seq.low, cursor + 20, sizeof(seq.low));
        relatedSampleIdentity = rpc::SampleIdentity{g, seq};
        hasRelatedSampleIdentity = true;
      } else if (pid == SMElement::PID_STATUS_INFO && length == 4) {
        // Four octets, big-endian flags: bit 0 (of the last octet) disposed,
        // bit 1 unregistered. Disposed wins when both are set (9.6.3.9).
        const uint8_t status = cursor[3];
        if ((status & 0x01) != 0) {
          changeKind = ChangeKind_t::NOT_ALIVE_DISPOSED;
        } else if ((status & 0x02) != 0) {
          changeKind = ChangeKind_t::NOT_ALIVE_UNREGISTERED;
        }
      } else if (pid == SMElement::PID_KEY_HASH && length == 16) {
        // A discovery instance's key is its GUID, so the 16-byte hash IS the
        // GUID (prefix 12 + entityKey 3 + entityKind 1; 9.6.3.8: a key of at
        // most 16 bytes is carried as-is).
        memcpy(keyHash.prefix.id.data(), cursor, keyHash.prefix.id.size());
        memcpy(keyHash.entityId.entityKey.data(), cursor + 12, keyHash.entityId.entityKey.size());
        memcpy(&keyHash.entityId.entityKind, cursor + 15, sizeof(EntityKind_t));
        hasKeyHash = true;
      }

      cursor += length;

      const std::size_t consumed = static_cast<std::size_t>(cursor - serializedData);
      const std::size_t alignment = (4 - (consumed % 4)) % 4;
      if (cursor + alignment > submessageEnd) {
        return false;
      }
      cursor += alignment;
    }

    if (!foundSentinel) {
      return false;
    }
  }

  const DataSize_t size = static_cast<DataSize_t>(submessageEnd - serializedData);

  RECV_LOG("Received data message size {}", static_cast<int>(size));

  // Capture the reader's pooled-slot generation atomically with the lookup and
  // dispatch through the guarded wrapper: the endpoint can be deleted (and its
  // slot reused) between resolving the pointer and delivering, and a stale
  // delivery must not reach the slot's NEXT endpoint (wrong topic/callback).
  Participant::ReaderRefs readers{};
  const std::size_t numReaders = resolveReaders(dataSubmsg.readerId, dataSubmsg.writerId,
                                                sourceState.sourceGuidPrefix, readers);
#if RECV_VERBOSE && RTPS_GLOBAL_VERBOSE
  if (numReaders == 0) {
    RECV_LOG("Couldn't find a reader with id: ");
    printEntityId(dataSubmsg.readerId);
  }
#endif
  Guid_t writerGuid{sourceState.sourceGuidPrefix, dataSubmsg.writerId};
  ReaderCacheChange change{changeKind,
                           writerGuid,
                           dataSubmsg.writerSN,
                           serializedData,
                           size,
                           hasRelatedSampleIdentity,
                           relatedSampleIdentity,
                           sourceState.sourceVendor,
                           hasKeyHash,
                           keyHash};
  for (std::size_t i = 0; i < numReaders; ++i) {
    readers[i].reader->newChangeIfCurrent(readers[i].generation, change);
  }

  return true;
}

std::size_t MessageReceiver::resolveReaders(const EntityId_t &readerId, const EntityId_t &writerId,
                                            const GuidPrefix_t &sourcePrefix,
                                            Participant::ReaderRefs &out) {
  // A submessage names its reader, or leaves it unnamed (ENTITYID_UNKNOWN,
  // RTPS 2.5 8.3.7.2: multicast, or a writer sending to several readers at
  // once); the unnamed form is for EVERY local reader matched to the writer -
  // two readers on one topic in this participant both get it (the first alone
  // used to). The SPDP reader is best-effort and matches no remote writer, so
  // the SPDP writer's unnamed DATA is routed to it directly (pc/tests/
  // rtps_spdp_unknown_reader.cpp). Each reader comes with its slot generation,
  // captured under the participant lock, for the *IfCurrent dispatch.
  if (readerId != ENTITYID_UNKNOWN) {
    uint32_t generation = 0;
    Reader *reader = mp_part->getReader(readerId, generation);
    if (reader == nullptr) {
      return 0;
    }
    out[0] = Participant::ReaderRef{reader, generation};
    return 1;
  }
  if (writerId == ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER) {
    uint32_t generation = 0;
    Reader *reader = mp_part->getReader(ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER, generation);
    if (reader == nullptr) {
      return 0;
    }
    out[0] = Participant::ReaderRef{reader, generation};
    return 1;
  }
  return mp_part->getReadersByWriterId(Guid_t{sourcePrefix, writerId}, out);
}

#ifdef RTPS_ENABLE_FRAGMENTATION
bool MessageReceiver::processDataFragSubmessage(MessageProcessingInfo &msgInfo,
                                                const SubmessageHeader &submsgHeader,
                                                const rtps::MessageSourceState &sourceState) {
  SubmessageDataFrag frag;
  if (!deserializeMessage(msgInfo, frag)) {
    return false;
  }

  const uint8_t *submessageStart = msgInfo.getPointerToCurrentPos();
  const uint8_t *submessageEnd =
      submessageStart + SubmessageHeader::getRawSize() + submsgHeader.octetsToNextHeader;
  const uint16_t submessageBodyOffset = static_cast<uint16_t>(
      sizeof(frag.extraFlags) + sizeof(frag.octetsToInlineQos) + frag.octetsToInlineQos);
  const uint8_t *serializedData =
      submessageStart + SubmessageHeader::getRawSize() + submessageBodyOffset;

  if (serializedData > submessageEnd) {
    return false;
  }

  // Skip an inlineQos ParameterList if present (a peer may attach a key hash to
  // the first fragment), mirroring processDataSubmessage.
  if ((submsgHeader.flags & FLAG_INLINE_QOS) != 0) {
    const uint8_t *cursor = serializedData;
    bool foundSentinel = false;
    while ((cursor + sizeof(uint16_t) + sizeof(uint16_t)) <= submessageEnd) {
      uint16_t pid = 0;
      uint16_t length = 0;
      memcpy(&pid, cursor, sizeof(pid));
      cursor += sizeof(pid);
      memcpy(&length, cursor, sizeof(length));
      cursor += sizeof(length);
      if (pid == SMElement::PID_SENTINEL) {
        foundSentinel = true;
        serializedData = cursor;
        break;
      }
      if (cursor + length > submessageEnd) {
        return false;
      }
      cursor += length;
      const std::size_t consumed = static_cast<std::size_t>(cursor - serializedData);
      const std::size_t alignment = (4 - (consumed % 4)) % 4;
      if (cursor + alignment > submessageEnd) {
        return false;
      }
      cursor += alignment;
    }
    if (!foundSentinel) {
      return false;
    }
  }

  if (serializedData > submessageEnd) {
    return false;
  }
  const DataSize_t fragDataLen = static_cast<DataSize_t>(submessageEnd - serializedData);

  Participant::ReaderRefs readers{};
  const std::size_t numReaders =
      resolveReaders(frag.readerId, frag.writerId, sourceState.sourceGuidPrefix, readers);
  Guid_t writerGuid{sourceState.sourceGuidPrefix, frag.writerId};
  for (std::size_t i = 0; i < numReaders; ++i) {
    readers[i].reader->newFragmentIfCurrent(readers[i].generation, writerGuid, frag.writerSN,
                                            frag.fragmentStartingNum, frag.fragmentsInSubmessage,
                                            frag.fragmentSize, frag.sampleSize, serializedData,
                                            fragDataLen, sourceState.sourceVendor);
  }
  return true;
}
#endif

bool MessageReceiver::processHeartbeatSubmessage(MessageProcessingInfo &msgInfo,
                                                 const rtps::MessageSourceState &sourceState) {
  SubmessageHeartbeat submsgHB;
  if (!deserializeMessage(msgInfo, submsgHB)) {
    return false;
  }

  // A HEARTBEAT addressed to the destination participant rather than to one
  // reader (readerId ENTITYID_UNKNOWN, RTPS 2.5 8.3.7.5): CycloneDDS sends its
  // SEDP and user-data heartbeats this way. Resolved through the writer, to
  // every reader matched to it, as the DATA path does.
  Participant::ReaderRefs readers{};
  const std::size_t numReaders =
      resolveReaders(submsgHB.readerId, submsgHB.writerId, sourceState.sourceGuidPrefix, readers);
  if (numReaders == 0) {
    return false;
  }
  for (std::size_t i = 0; i < numReaders; ++i) {
    readers[i].reader->onNewHeartbeatIfCurrent(readers[i].generation, submsgHB,
                                               sourceState.sourceGuidPrefix);
  }
  mp_part->refreshRemoteParticipantLiveliness(sourceState.sourceGuidPrefix);
  return true;
}

bool MessageReceiver::processAckNackSubmessage(MessageProcessingInfo &msgInfo,
                                               const rtps::MessageSourceState &sourceState) {
  SubmessageAckNack submsgAckNack;
  if (!deserializeMessage(msgInfo, submsgAckNack)) {
    return false;
  }

  uint32_t writerGen = 0;
  Writer *writer = mp_part->getWriter(submsgAckNack.writerId, writerGen);
  if (writer != nullptr) {
    writer->onNewAckNackIfCurrent(writerGen, submsgAckNack, sourceState.sourceGuidPrefix);
    return true;
  } else {
    return false;
  }
}

bool MessageReceiver::processGapSubmessage(MessageProcessingInfo &msgInfo,
                                           const rtps::MessageSourceState &sourceState) {
  SubmessageGap submsgGap;
  if (!deserializeMessage(msgInfo, submsgGap)) {
    return false;
  }

  Participant::ReaderRefs readers{};
  const std::size_t numReaders =
      resolveReaders(submsgGap.readerId, submsgGap.writerId, sourceState.sourceGuidPrefix, readers);
  if (numReaders == 0) {
    return false;
  }
  for (std::size_t i = 0; i < numReaders; ++i) {
    readers[i].reader->onNewGapIfCurrent(readers[i].generation, submsgGap,
                                         sourceState.sourceGuidPrefix);
  }
  return true;
}
#undef RECV_VERBOSE
