// Best-effort saturation: a BEST_EFFORT (StatelessWriter) publisher bursting
// far faster than the send path must NOT collapse. This is the regression pair
// for rammp-org/pace-racer-fw#14:
//  - with growable (dynamic, the host/CI default) history, delivery must be
//    (near-)lossless - the guaranteed progress() machinery drains everything;
//  - with a full static ring the engine now degrades to KEEP_LAST drop-oldest
//    (progress() clamps a cursor that fell behind the ring instead of sending
//    nothing) and surfaces every overwritten sample via the facade's
//    rate-limited warning and Diagnostics::Writer::history_overwrite_drops.
//    The interop harness and the static-storage sanitizer job ALSO build and
//    run this test in a static-storage variant (RTPS_STORAGE_STATIC +
//    RTPS_CFG_HISTORY_SIZE_STATELESS=2, the ESP32 profile's ring), where it
//    requires overflow drops to have occurred, every sample to be delivered or
//    counted as dropped, and the burst's last sample to go out (the send path
//    did not stall).
//
// Exits 0 on success.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "cdr.hpp"
#include "rtps/config.hpp"
#include "rtps/utils/Diagnostics.hpp"
#include "rtps_participant.hpp"

#include "rtps_common.hpp"

struct StringMsg {
  std::string data;
};

inline std::span<const uint8_t> u8_span(const std::vector<std::byte> &bytes) {
  return {reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size()};
}

using namespace std::chrono_literals;

int main() {
  using Reliability = espp::RtpsParticipant::Reliability;
  const char *type = "std_msgs::msg::dds_::String_";
  const char *topic = "saturation_topic";

  std::string ip;
  // Portable interface discovery (rtps_common.hpp builds on POSIX and MSVC);
  // the loopback fallback means no usable interface was found.
  ip = rtps_test::guess_local_ipv4();
  if (ip.rfind("127.", 0) == 0) {
    std::printf("no iface\n");
    return 1;
  }

  espp::RtpsParticipant pub({.interface_address = ip, .log_level = espp::Logger::Verbosity::WARN});
  espp::RtpsParticipant sub({.interface_address = ip, .log_level = espp::Logger::Verbosity::WARN});
  std::atomic<int> received{0};
  // The burst's last sample (its CDR string "s<kBurst-1>") arrived.
  constexpr int kBurst = 500;
  const std::string last_text = "s" + std::to_string(kBurst - 1);
  std::atomic<bool> last_received{false};
  if (!pub.start() || !sub.start() ||
      !pub.add_writer(
          {.topic = topic, .type_name = type, .reliability = Reliability::BEST_EFFORT}) ||
      !sub.add_reader({.topic = topic,
                       .type_name = type,
                       .reliability = Reliability::BEST_EFFORT,
                       .on_sample = [&](std::span<const uint8_t> sample) {
                         received.fetch_add(1);
                         // a CDR string: length, the characters, then NUL
                         const std::string needle = last_text + '\0';
                         if (std::search(sample.begin(), sample.end(), needle.begin(),
                                         needle.end()) != sample.end()) {
                           last_received = true;
                         }
                       }})) {
    std::printf("setup failed\n");
    return 1;
  }

  // Wait for the match (paced pre-publishes until one lands).
  const auto match_deadline = std::chrono::steady_clock::now() + 15s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < match_deadline) {
    auto bytes = cdr::serialize<cdr::xcdr1>(StringMsg{"probe"});
    if (bytes)
      (void)pub.publish(topic, u8_span(*bytes));
    std::this_thread::sleep_for(20ms);
  }
  if (received.load() == 0) {
    std::printf("never matched\n");
    return 1;
  }
  received.store(0);

  // Saturation burst: publish back-to-back, no pacing. Sized so the burst's
  // total datagram volume fits a default kernel UDP receive buffer: the loss
  // guarded here is the WRITER silently failing to send (history collapse) -
  // receiver-side kernel drops from a multi-hundred-KB burst are genuine
  // best-effort wire loss and would flake the lossless assertion (observed in
  // the slower interop container, where 5000 samples publish in <20 ms).
  // (~500 datagrams: a default linux rmem of ~208 KB holds ~800 small
  // datagrams after per-skb accounting overhead, so 500 leaves real margin.
  // Margin, not immunity: the guaranteed-drain chain sends the burst
  // back-to-back at pool speed, so a receiver draining concurrently in a slow
  // container can still shed a few percent - hence the dynamic floor's slack
  // below.)
  int published_ok = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kBurst; ++i) {
    auto bytes = cdr::serialize<cdr::xcdr1>(StringMsg{"s" + std::to_string(i)});
    if (bytes && pub.publish(topic, u8_span(*bytes)))
      ++published_ok;
  }
  const auto burst_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
          .count();
  // Drain: with dynamic history nothing may be dropped, so wait until the
  // count stops growing (bounded), then judge.
  int got = received.load();
  const auto drain_deadline = std::chrono::steady_clock::now() + 20s;
  while (std::chrono::steady_clock::now() < drain_deadline) {
    std::this_thread::sleep_for(250ms);
    const int now = received.load();
    if (now == got && now > 0) {
      break; // settled
    }
    got = now;
  }
  got = received.load();
  std::printf("published_ok=%d/%d in %lld ms; received=%d (%.1f%%), the last one (%s): %s\n",
              published_ok, kBurst, (long long)burst_ms, got, 100.0 * got / kBurst,
              last_text.c_str(), last_received ? "yes" : "no");
  pub.stop();
  sub.stop();
  if (published_ok != kBurst) {
    std::printf("FAIL: publish() rejected samples under saturation\n");
    return 1;
  }
  const uint32_t drops = rtps::Diagnostics::Writer::history_overwrite_drops.load();
  std::printf("history_overwrite_drops=%u\n", drops);
#if defined(RTPS_STORAGE_STATIC)
  // Static KEEP_LAST ring (the interop harness builds this variant with
  // HISTORY_SIZE_STATELESS=2). The DETERMINISTIC properties of the fix:
  //  1. the burst overflows and every overwrite is COUNTED (drops > 0 - the
  //     overwrite accounting and the publish()-side warning path);
  //  2. accounting conserves: every sample is either delivered or counted as
  //     dropped (received + drops == burst on the loss-free loopback; a small
  //     slack tolerates scheduling stragglers);
  //  3. the send path does not stall: once the burst stops, the ring's live
  //     samples go out, the burst's LAST sample among them. A send cursor left
  //     on an overwritten sequence number (the pre-fix bug, now prevented by
  //     newChange()'s cursor advance and progress()'s clamp) sends nothing
  //     from then on.
  // The delivered COUNT is not asserted: it is the number of send jobs the
  // pool manages to run while the burst overwrites the ring, which is pure
  // scheduling (1.6%-74% observed with the fix in place - and the same range
  // without progress()'s clamp, newChange() keeping the cursor valid), so a
  // floor on it flaked on CI without telling a working engine from a broken
  // one.
  if (drops == 0) {
    std::printf("FAIL: static ring never overflowed - the KEEP_LAST path was not exercised "
                "(HISTORY_SIZE_STATELESS=%u; this variant expects 2, "
                "-DRTPS_CFG_HISTORY_SIZE_STATELESS=2)\n",
                static_cast<unsigned>(rtps::Config::HISTORY_SIZE_STATELESS));
    return 1;
  }
  if (got + static_cast<int>(drops) < (kBurst * 95) / 100) {
    std::printf("FAIL: accounting leak (received %d + drops %u < burst %d)\n", got, drops, kBurst);
    return 1;
  }
  if (!last_received) {
    std::printf("FAIL: the burst's last sample never went out - the send path stalled\n");
    return 1;
  }
#else
  // Growable (dynamic) history - the host/CI default. The DETERMINISTIC
  // property: a dynamic history never overwrites, so every sample must reach
  // the wire (drops == 0, and publish accepted all - asserted above). The
  // delivered fraction is best-effort UDP: the guaranteed-drain chain sends
  // the burst back-to-back at pool speed (no retry-timer metering), so a
  // slower receiver's kernel buffer can shed a few percent as genuine wire
  // loss (observed: 100% on host, ~95% in the interop container). A
  // chain/parking regression instead delivers at most the pool-queue prefix
  // of the burst (~64/500 = 13%), far below this floor.
  if (drops != 0) {
    std::printf("FAIL: dynamic history reported overwrite drops (%u)\n", drops);
    return 1;
  }
  if (got < (kBurst * 80) / 100) {
    std::printf("FAIL: saturation collapse (%d/%d delivered)\n", got, kBurst);
    return 1;
  }
#endif
  std::printf("PASS\n");
  return 0;
}
