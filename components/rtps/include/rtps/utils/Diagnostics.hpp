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

#ifndef RTPS_DIAGNOSTICS_H
#define RTPS_DIAGNOSTICS_H

#include <atomic>
#include <stdint.h>

namespace rtps {
namespace Diagnostics {
// All counters are atomic: they are bumped from transport/receive worker
// threads and read from application threads (plain uint32_t was a data race).

namespace ThreadPool {
extern std::atomic<uint32_t> dropped_incoming_packets_usertraffic;
extern std::atomic<uint32_t> dropped_incoming_packets_metatraffic;

extern std::atomic<uint32_t> dropped_outgoing_packets_usertraffic;
extern std::atomic<uint32_t> dropped_outgoing_packets_metatraffic;

extern std::atomic<uint32_t> processed_incoming_metatraffic;
extern std::atomic<uint32_t> processed_outgoing_metatraffic;
extern std::atomic<uint32_t> processed_incoming_usertraffic;
extern std::atomic<uint32_t> processed_outgoing_usertraffic;

extern std::atomic<uint32_t> max_ever_elements_outgoing_usertraffic_queue;
extern std::atomic<uint32_t> max_ever_elements_incoming_usertraffic_queue;

extern std::atomic<uint32_t> max_ever_elements_outgoing_metatraffic_queue;
extern std::atomic<uint32_t> max_ever_elements_incoming_metatraffic_queue;
} // namespace ThreadPool

namespace StatefulReader {
extern std::atomic<uint32_t> sfr_unexpected_sn;
extern std::atomic<uint32_t> sfr_retransmit_requests;
} // namespace StatefulReader

namespace Writer {
/// UNSENT samples overwritten by KEEP_LAST history overflow across all writers
/// (a saturated publisher outrunning the send path). See also the per-writer
/// rtps::Writer::historyDrops() and the facade's rate-limited publish warning.
extern std::atomic<uint32_t> history_overwrite_drops;
} // namespace Writer

namespace Network {
extern std::atomic<uint32_t> lwip_allocation_failures;
}

namespace OS {
extern std::atomic<uint32_t> current_free_heap_size;
}

namespace SEDP {
extern std::atomic<uint32_t> max_ever_remote_participants;
extern std::atomic<uint32_t> current_remote_participants;

extern std::atomic<uint32_t> max_ever_matched_reader_proxies;
extern std::atomic<uint32_t> current_max_matched_reader_proxies;

extern std::atomic<uint32_t> max_ever_matched_writer_proxies;
extern std::atomic<uint32_t> current_max_matched_writer_proxies;

extern std::atomic<uint32_t> max_ever_unmatched_reader_proxies;
extern std::atomic<uint32_t> current_max_unmatched_reader_proxies;

extern std::atomic<uint32_t> max_ever_unmatched_writer_proxies;
extern std::atomic<uint32_t> current_max_unmatched_writer_proxies;

/// Walks of the known remote endpoint registries against every local
/// endpoint (SEDPAgent::matchKnownRemoteEndpoints): on each local endpoint
/// creation and deletion, each departed participant, and each dispose that
/// freed a proxy.
extern std::atomic<uint32_t> known_endpoint_match_walks;
} // namespace SEDP

} // namespace Diagnostics
} // namespace rtps

#endif
