// Host-buildable unit tests for the MonitorService wire codec
// (include/detail/monitor_protocol.hpp). From the repository root:
//   ./run_host_tests.sh monitor_host_test
//
// The codec needs no ESP-IDF headers; these are golden encode/decode tests so
// the browser console and any host tool can rely on the byte layout.

#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include <doctest/doctest.h>

#include "detail/monitor_protocol.hpp"
#include "golden_vectors.hpp"

namespace mp = espp::detail::monitor_protocol;
namespace sf = espp::stream_frame;

TEST_CASE("heap roundtrip") {
  std::vector<mp::HeapRegion> regions = {
      {.flags = 0x1800,
       .free_bytes = 100000,
       .min_free_bytes = 90000,
       .largest_free_block = 65536,
       .allocated_bytes = 200000,
       .total_size = 300000},
      {.flags = 0x400,
       .free_bytes = 1,
       .min_free_bytes = 2,
       .largest_free_block = 3,
       .allocated_bytes = 4,
       .total_size = 5},
  };
  const auto p = mp::encode_heap(regions);
  CHECK(p.size() == 1 + 2 * 24);
  CHECK(p[0] == 2);
  // golden: first region, flags 0x1800 little-endian, free 100000 = 0x000186A0
  CHECK((p[1] == 0x00 && p[2] == 0x18 && p[3] == 0x00 && p[4] == 0x00));
  CHECK((p[5] == 0xA0 && p[6] == 0x86 && p[7] == 0x01 && p[8] == 0x00));
  const auto d = mp::decode_heap(p);
  CHECK((d && d->size() == 2));
  if (d && d->size() == 2) {
    CHECK(
        ((*d)[0].flags == 0x1800 && (*d)[0].free_bytes == 100000 && (*d)[0].total_size == 300000));
    CHECK(((*d)[1].largest_free_block == 3 && (*d)[1].allocated_bytes == 4));
  }
  // truncated: declared 2 regions, only one present
  CHECK(!mp::decode_heap(std::span<const uint8_t>(p.data(), 1 + 24)));
  CHECK(!mp::decode_heap({}));
  // the cap drops whole regions from the end (the service passes its
  // max_payload(); 1 count byte + 24 per region)
  size_t nh = 0;
  const auto capped = mp::encode_heap(regions, 1 + 24 + 5, &nh);
  CHECK((nh == 1 && capped[0] == 1 && capped.size() == 25));
  CHECK((mp::decode_heap(capped) && mp::decode_heap(capped)->size() == 1));
  size_t nz = 9;
  CHECK((mp::encode_heap(regions, 10, &nz).size() == 1 && nz == 0));
  // empty list
  const auto e = mp::encode_heap({});
  CHECK((e.size() == 1 && e[0] == 0));
  CHECK((mp::decode_heap(e) && mp::decode_heap(e)->empty()));
}

TEST_CASE("tasks roundtrip and cap") {
  std::vector<mp::TaskEntry> tasks = {
      {.name = "main", .cpu_percent = 12, .high_water_mark = 3000, .priority = 1, .core_id = 0},
      {.name = "IDLE1", .cpu_percent = 88, .high_water_mark = 500, .priority = 0, .core_id = 1},
      {.name = "tiT", .cpu_percent = 0, .high_water_mark = 1234, .priority = 18, .core_id = -1},
  };
  size_t encoded = 0;
  const auto p = mp::encode_tasks(tasks, sf::kMaxPayloadSize, &encoded);
  CHECK((encoded == 3 && p[0] == 3));
  // golden first record: [4]"main"[12][0xB8 0x0B 0 0][1][0]
  const uint8_t golden[] = {3, 4, 'm', 'a', 'i', 'n', 12, 0xB8, 0x0B, 0, 0, 1, 0};
  CHECK((p.size() >= sizeof(golden) && std::equal(golden, golden + sizeof(golden), p.begin())));
  const auto d = mp::decode_tasks(p);
  CHECK((d && d->size() == 3));
  if (d && d->size() == 3) {
    CHECK(((*d)[1].name == "IDLE1" && (*d)[1].cpu_percent == 88 && (*d)[1].core_id == 1));
    CHECK(((*d)[2].core_id == -1 && (*d)[2].priority == 18 && (*d)[2].high_water_mark == 1234));
  }
  // truncated payload is rejected
  CHECK(!mp::decode_tasks(std::span<const uint8_t>(p.data(), p.size() - 1)));
  // the cap drops whole entries from the end
  size_t n2 = 0;
  const auto capped = mp::encode_tasks(tasks, 1 + mp::task_entry_size("main") + 3, &n2);
  CHECK((n2 == 1 && capped[0] == 1 && capped.size() == 1 + mp::task_entry_size("main")));
  // the service caps the payload so the whole frame (9-byte header + CRC)
  // fits its max_frame_bytes: with the default 4096 that is a 4083-byte payload
  const size_t service_cap = 4096 - (sf::kHeaderSize + sf::kCrcSize);
  CHECK(service_cap == 4083);
  size_t n4 = 0;
  std::vector<mp::TaskEntry> lots(400, {.name = std::string(16, 'y'),
                                        .cpu_percent = 1,
                                        .high_water_mark = 1,
                                        .priority = 1,
                                        .core_id = 0});
  const auto fitted = mp::encode_tasks(lots, service_cap, &n4);
  CHECK((fitted.size() <= service_cap && n4 == fitted[0] && n4 < 400));
  CHECK(mp::build_frame(mp::Type::Tasks, fitted).size() <= 4096);
  // a 4096-byte payload never overflows: 500 tasks with long names
  std::vector<mp::TaskEntry> many(500, {.name = std::string(40, 'x'),
                                        .cpu_percent = 1,
                                        .high_water_mark = 1,
                                        .priority = 1,
                                        .core_id = 0});
  size_t n3 = 0;
  const auto big = mp::encode_tasks(many, sf::kMaxPayloadSize, &n3);
  CHECK((big.size() <= sf::kMaxPayloadSize && n3 < 500 && n3 == big[0]));
  CHECK((mp::decode_tasks(big) && mp::decode_tasks(big)->size() == n3));
  // a name longer than 255 bytes is truncated on the wire
  std::vector<mp::TaskEntry> longname = {{.name = std::string(300, 'n'),
                                          .cpu_percent = 0,
                                          .high_water_mark = 0,
                                          .priority = 0,
                                          .core_id = 0}};
  const auto ln = mp::encode_tasks(longname);
  CHECK((mp::decode_tasks(ln) && (*mp::decode_tasks(ln))[0].name.size() == 255));
}

TEST_CASE("set stream and replies") {
  const auto p = mp::encode_set_stream(true, 250, mp::kStreamHeap | mp::kStreamTasks);
  const uint8_t golden[] = {1, 0xFA, 0x00, 0x03};
  CHECK((p.size() == 4 && std::equal(golden, golden + 4, p.begin())));
  const auto r = mp::decode_set_stream(p);
  CHECK((r && r->enable && r->period_ms == 250 && r->what == 3));
  CHECK(!mp::decode_set_stream(std::span<const uint8_t>(p.data(), 3)));
  CHECK(mp::encode_ok(0x03) == std::vector<uint8_t>{0x03});
  const auto e = mp::encode_error(0x02, 95, "no");
  const uint8_t eg[] = {0x02, 95, 0, 0, 0, 'n', 'o'};
  CHECK((e.size() == 7 && std::equal(eg, eg + 7, e.begin())));
}

TEST_CASE("frames") {
  // device->host types set the frame reply flag; requests do not
  const auto req = mp::build_frame(mp::Type::GetHeap, {}, 8);
  CHECK((req.size() == 9 + 4 && req[2] == 0x10 && req[3] == 8 && req[4] == 0x01));
  const auto rep = mp::build_frame(mp::Type::Heap, mp::encode_heap({}), 9);
  CHECK((rep[2] == 0x11 && rep[3] == 9 && rep[4] == 0x81));
  sf::StreamParser parser;
  std::vector<uint8_t> stream(req);
  stream.insert(stream.end(), rep.begin(), rep.end());
  const auto frames = parser.feed(stream);
  CHECK((frames.size() == 2 && !frames[0].is_reply() && frames[1].is_reply() &&
         frames[1].module == 9 && frames[1].payload.size() == 1));
  // correlation: a request may carry a u16 id; a reply built with the
  // request's id (what MonitorService::handle_frame does for every reply)
  // echoes it, a streamed event (built without one) carries none
  const auto creq = mp::build_frame(mp::Type::GetTasks, {}, 8, 0xBEEF);
  sf::StreamParser p2;
  const auto cf = p2.feed(creq);
  CHECK((cf.size() == 1 && cf[0].has_correlation() && *cf[0].correlation == 0xBEEF &&
         creq.size() == 9 + 2 + 4 && (creq[2] & 0x02) != 0));
  const auto crep = mp::build_frame(mp::Type::Tasks, mp::encode_tasks({}), 8, cf[0].correlation);
  const auto cr = sf::StreamParser{}.feed(crep);
  CHECK(
      (cr.size() == 1 && cr[0].is_reply() && cr[0].correlation == std::optional<uint16_t>(0xBEEF)));
  const auto ev = mp::build_frame(mp::Type::Heap, mp::encode_heap({}), 8);
  const auto er = sf::StreamParser{}.feed(ev);
  CHECK((er.size() == 1 && !er[0].has_correlation()));
  // the largest correlated frame the service may build under the default
  // 4096-byte cap: max header (11) + payload + crc (4) <= 4096
  CHECK(sf::kMaxHeaderSize + (4096 - sf::kMaxHeaderSize - sf::kCrcSize) + sf::kCrcSize == 4096);
}

// ---- golden vectors shared with the system console ---------------------------
// monitor_vectors.txt (next to this file) holds every espp.monitor message, as
// payload bytes and as the system console's JS codec represents it (JSON);
// components/system/web/test/system_codec_test.js checks the console against
// it. Regenerate after a deliberate protocol change, from components/monitor/test:
//   monitor_host_test --no-skip -tc="generate the vectors file"
namespace {
using espp::test::GoldenVector;
using espp::test::json_num;
using espp::test::json_str;

constexpr const char *kVectorsFile = "monitor_vectors.txt";

std::string heap_json(const std::vector<mp::HeapRegion> &regions) {
  std::string out = "[";
  for (const auto &r : regions)
    out += std::string(out.size() > 1 ? "," : "") + "{\"flags\":" + json_num(r.flags) +
           ",\"free\":" + json_num(r.free_bytes) + ",\"minFree\":" + json_num(r.min_free_bytes) +
           ",\"largest\":" + json_num(r.largest_free_block) +
           ",\"allocated\":" + json_num(r.allocated_bytes) +
           ",\"total\":" + json_num(r.total_size) + "}";
  return out + "]";
}
std::string tasks_json(const std::vector<mp::TaskEntry> &tasks) {
  std::string out = "[";
  for (const auto &t : tasks)
    out += std::string(out.size() > 1 ? "," : "") + "{\"name\":" + json_str(t.name) +
           ",\"cpu\":" + json_num(t.cpu_percent) + ",\"hwm\":" + json_num(t.high_water_mark) +
           ",\"prio\":" + json_num(t.priority) + ",\"core\":" + json_num(t.core_id) + "}";
  return out + "]";
}

std::vector<GoldenVector> monitor_vectors() {
  using T = mp::Type;
  std::vector<GoldenVector> v;
  v.push_back({"get_heap", false, uint8_t(T::GetHeap), {}, "{}"});
  v.push_back({"get_tasks", false, uint8_t(T::GetTasks), {}, "{}"});
  for (const auto &[name, enable, period, what] :
       {std::tuple{"set_stream heap and tasks", true, uint16_t{500},
                   uint8_t(mp::kStreamHeap | mp::kStreamTasks)},
        std::tuple{"set_stream tasks", true, uint16_t{0xFFFF}, mp::kStreamTasks},
        std::tuple{"set_stream off", false, uint16_t{0}, uint8_t{0}}})
    v.push_back({name, false, uint8_t(T::SetStream), mp::encode_set_stream(enable, period, what),
                 "{\"enable\":" + espp::test::json_bool(enable) +
                     ",\"periodMs\":" + json_num(period) + ",\"what\":" + json_num(what) + "}"});
  const std::vector<mp::HeapRegion> heap{{.flags = 1u << 11,
                                          .free_bytes = 200'000,
                                          .min_free_bytes = 150'000,
                                          .largest_free_block = 110'592,
                                          .allocated_bytes = 120'000,
                                          .total_size = 320'000},
                                         {.flags = (1u << 10) | (1u << 12),
                                          .free_bytes = 4'000'000'000u,
                                          .min_free_bytes = 0,
                                          .largest_free_block = 0xFFFF'FFFFu,
                                          .allocated_bytes = 1,
                                          .total_size = 8u << 20}};
  v.push_back({"heap", true, uint8_t(T::Heap), mp::encode_heap(heap), heap_json(heap)});
  v.push_back({"heap, no regions", true, uint8_t(T::Heap), mp::encode_heap({}), "[]"});
  const std::vector<mp::TaskEntry> tasks{
      {.name = "main", .cpu_percent = 12, .high_water_mark = 2048, .priority = 1, .core_id = 0},
      {.name = "IDLE1", .cpu_percent = 88, .high_water_mark = 512, .priority = 0, .core_id = 1},
      {.name = "unpinned \"worker\"",
       .cpu_percent = 0,
       .high_water_mark = 0xFFFF'FFFFu,
       .priority = 24,
       .core_id = -1},
      {.name = "", .cpu_percent = 100, .high_water_mark = 0, .priority = 255, .core_id = -2}};
  v.push_back({"tasks", true, uint8_t(T::Tasks), mp::encode_tasks(tasks), tasks_json(tasks)});
  v.push_back({"tasks, none", true, uint8_t(T::Tasks), mp::encode_tasks({}), "[]"});
  v.push_back(
      {"ok", true, uint8_t(T::Ok), mp::encode_ok(uint8_t(T::SetStream)), "{\"requestType\":3}"});
  v.push_back({"error", true, uint8_t(T::Error),
               mp::encode_error(uint8_t(T::GetTasks), 2, "no trace facility"),
               "{\"requestType\":2,\"code\":2,\"message\":\"no trace facility\"}"});
  return v;
}
} // namespace

TEST_CASE("the vectors decode with the C++ codec") {
  for (const auto &v : monitor_vectors()) {
    CAPTURE(v.name);
    if (v.type == uint8_t(mp::Type::SetStream))
      CHECK(mp::decode_set_stream(v.payload).has_value());
    if (v.type == uint8_t(mp::Type::Heap))
      CHECK(mp::decode_heap(v.payload).has_value());
    if (v.type == uint8_t(mp::Type::Tasks))
      CHECK(mp::decode_tasks(v.payload).has_value());
  }
}

TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file(kVectorsFile, monitor_vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "espp.monitor v1 golden vectors, written by monitor_host_test (\"generate the vectors\n"
      "file\"); edit the catalogue there, not this file. Checked by that test and by\n"
      "components/system/web/test/system_codec_test.js.",
      monitor_vectors());
}
