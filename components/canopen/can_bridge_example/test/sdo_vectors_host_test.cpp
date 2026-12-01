// SDO conversations with the simulated DS402 node (main/simulated_ds402_node.hpp,
// the C++ SDO server) that the DS402 panel's SDO codec and transfers are
// checked against: components/canopen/web/test/sdo_codec_test.js reads
// sdo_vectors.txt (next to this file). Each conversation is the panel call it
// stands for, every request (built with the canopen component's client
// helpers where it has one, by hand for the segmented download it lacks) and
// the node's response to it, and the result. Regenerate the file after a
// deliberate change, from components/canopen/can_bridge_example/test:
//   sdo_vectors_host_test --no-skip -tc="generate the vectors file"
//
// Line format: conversation <TAB> call|c2s|s2c|result <TAB> CAN data (hex) <TAB> JSON

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "golden_vectors.hpp"
#include "simulated_ds402_node.hpp"

namespace co = espp::detail::canopen;
using can_bridge::SimulatedDs402Node;
using espp::detail::CanFrame;
using espp::test::json_bool;
using espp::test::json_num;
using espp::test::to_hex;
using Frames = SimulatedDs402Node::Frames;

namespace {
constexpr uint8_t kNode = 7;
constexpr const char *kVectorsFile = "sdo_vectors.txt";

struct Line {
  std::string conversation, kind, hex, json;
};

std::string bytes_json(std::span<const uint8_t> b) {
  std::string out = "[";
  for (size_t i = 0; i < b.size(); i++)
    out += std::string(i ? "," : "") + json_num(b[i]);
  return out + "]";
}

CanFrame request_frame() {
  CanFrame f;
  f.id = co::COB_SDO_RX_BASE + kNode;
  f.dlc = 8;
  return f;
}

// The response JSON, as the panel's codec reads it, from the C++ parser (a
// download segment acknowledgement, scs=1, has no parser type: read its toggle).
std::string response_json(const CanFrame &f) {
  const auto r = co::parse_sdo_response(f);
  using T = co::SdoResponse::Type;
  switch (r.type) {
  case T::ExpeditedUpload:
    return "{\"response\":\"upload\",\"expedited\":true,\"data\":" +
           bytes_json(std::span<const uint8_t>(r.data.data(), r.len)) + "}";
  case T::SegmentedUploadInit:
    return std::string("{\"response\":\"upload\",\"expedited\":false,\"total\":") +
           (r.size_indicated ? json_num(r.total_size) : "null") + "}";
  case T::UploadSegment:
    return "{\"response\":\"uploadSegment\",\"toggle\":" + json_num(r.toggle ? 1 : 0) +
           ",\"data\":" + bytes_json(std::span<const uint8_t>(r.data.data(), r.len)) +
           ",\"last\":" + json_bool(r.last) + "}";
  case T::DownloadOk:
    return "{\"response\":\"download\"}";
  case T::Abort:
    return "{\"response\":\"abort\",\"code\":" + json_num(r.abort_code) + "}";
  case T::Unknown:
    break;
  }
  REQUIRE_MESSAGE((f.data[0] & 0xE0) == 0x20, "unexpected SDO response");
  return "{\"response\":\"downloadSegment\",\"toggle\":" + json_num((f.data[0] >> 4) & 1) + "}";
}

class Recorder {
public:
  explicit Recorder(std::string name)
      : name_(std::move(name)) {}
  // send one request to the node, record it and the node's response
  CanFrame exchange(SimulatedDs402Node &node, const CanFrame &request, const std::string &json) {
    lines_.push_back({name_, "c2s", to_hex(request.data), json});
    Frames out;
    node.process(request, out);
    const auto it = std::find_if(out.begin(), out.end(), [](const CanFrame &f) {
      return f.id == co::COB_SDO_TX_BASE + kNode;
    });
    REQUIRE_MESSAGE(it != out.end(), name_, ": the node did not answer");
    REQUIRE(it->dlc == 8);
    lines_.push_back({name_, "s2c", to_hex(it->data), response_json(*it)});
    return *it;
  }
  // a request the node does not answer (an abort from the client)
  void send(SimulatedDs402Node &node, const CanFrame &request, const std::string &json) {
    lines_.push_back({name_, "c2s", to_hex(request.data), json});
    Frames out;
    node.process(request, out);
  }
  void add(const std::string &kind, const std::string &json) {
    lines_.push_back({name_, kind, "", json});
  }
  const std::vector<Line> &lines() const { return lines_; }

private:
  std::string name_;
  std::vector<Line> lines_;
};

std::string mux_json(uint16_t index, uint8_t sub) {
  return "\"index\":" + json_num(index) + ",\"sub\":" + json_num(sub);
}

// The panel's sdoUpload(index, sub[, {maxBytes}]) as a conversation.
std::vector<Line> upload(SimulatedDs402Node &node, const std::string &name, uint16_t index,
                         uint8_t sub, std::optional<uint32_t> max_bytes = std::nullopt) {
  Recorder rec(name);
  rec.add("call", "{\"fn\":\"upload\"," + mux_json(index, sub) +
                      (max_bytes ? ",\"maxBytes\":" + json_num(*max_bytes) : "") + "}");
  auto init =
      co::parse_sdo_response(rec.exchange(node, co::make_sdo_upload_request(kNode, index, sub),
                                          "{\"request\":\"upload\"," + mux_json(index, sub) + "}"));
  using T = co::SdoResponse::Type;
  if (init.type == T::Abort) {
    rec.add("result", "{\"abort\":" + json_num(init.abort_code) + "}");
    return rec.lines();
  }
  if (init.type == T::ExpeditedUpload) {
    rec.add("result",
            "{\"data\":" + bytes_json(std::span<const uint8_t>(init.data.data(), init.len)) + "}");
    return rec.lines();
  }
  REQUIRE(init.type == T::SegmentedUploadInit);
  if (max_bytes && init.size_indicated && init.total_size > *max_bytes) {
    // the panel declines an oversized transfer with an "out of memory" abort
    rec.send(node, co::make_sdo_abort(kNode, index, sub, 0x05040005),
             "{\"request\":\"abort\"," + mux_json(index, sub) +
                 ",\"code\":" + json_num(0x05040005) + "}");
    rec.add("result", "{\"declined\":" + json_num(init.total_size) + "}");
    return rec.lines();
  }
  std::vector<uint8_t> data;
  bool toggle = false;
  for (;;) {
    auto seg = co::parse_sdo_response(rec.exchange(
        node, co::make_sdo_upload_segment_request(kNode, toggle),
        "{\"request\":\"uploadSegment\",\"toggle\":" + json_num(toggle ? 1 : 0) + "}"));
    REQUIRE(seg.type == T::UploadSegment);
    data.insert(data.end(), seg.data.begin(), seg.data.begin() + seg.len);
    toggle = !toggle;
    if (seg.last)
      break;
  }
  rec.add("result", "{\"data\":" + bytes_json(data) + "}");
  return rec.lines();
}

// The panel's sdoDownload(index, sub, bytes) as a conversation: expedited for
// 1..4 bytes, else a segmented download (initiate with the size, then 7-byte
// segments, the last one flagged).
std::vector<Line> download(SimulatedDs402Node &node, const std::string &name, uint16_t index,
                           uint8_t sub, const std::vector<uint8_t> &bytes) {
  Recorder rec(name);
  rec.add("call",
          "{\"fn\":\"download\"," + mux_json(index, sub) + ",\"data\":" + bytes_json(bytes) + "}");
  using T = co::SdoResponse::Type;
  auto finish = [&](const CanFrame &resp) -> bool {
    const auto r = co::parse_sdo_response(resp);
    if (r.type == T::Abort) {
      rec.add("result", "{\"abort\":" + json_num(r.abort_code) + "}");
      return true;
    }
    return false;
  };
  if (bytes.size() <= 4) {
    const auto resp = rec.exchange(node, co::make_sdo_expedited_download(kNode, index, sub, bytes),
                                   "{\"request\":\"expeditedDownload\"," + mux_json(index, sub) +
                                       ",\"data\":" + bytes_json(bytes) + "}");
    if (!finish(resp)) {
      REQUIRE(co::parse_sdo_response(resp).type == T::DownloadOk);
      rec.add("result", "{}");
    }
    return rec.lines();
  }
  CanFrame init = request_frame();
  init.data[0] = 0x21; // ccs=1, e=0, s=1
  co::put_le(index, &init.data[1], 2);
  init.data[3] = sub;
  co::put_le(static_cast<uint32_t>(bytes.size()), &init.data[4], 4);
  const auto init_resp = rec.exchange(node, init,
                                      "{\"request\":\"downloadInitiate\"," + mux_json(index, sub) +
                                          ",\"total\":" + json_num(bytes.size()) + "}");
  if (finish(init_resp))
    return rec.lines();
  REQUIRE(co::parse_sdo_response(init_resp).type == T::DownloadOk);
  bool toggle = false;
  for (size_t offset = 0; offset < bytes.size(); offset += 7) {
    const size_t n = std::min<size_t>(7, bytes.size() - offset);
    const bool last = offset + n >= bytes.size();
    CanFrame seg = request_frame();
    seg.data[0] = static_cast<uint8_t>((toggle ? 0x10 : 0) | ((7 - n) << 1) | (last ? 1 : 0));
    std::copy_n(bytes.begin() + static_cast<std::ptrdiff_t>(offset), n, seg.data.begin() + 1);
    const std::span<const uint8_t> chunk(bytes.data() + offset, n);
    const auto resp =
        rec.exchange(node, seg,
                     "{\"request\":\"downloadSegment\",\"toggle\":" + json_num(toggle ? 1 : 0) +
                         ",\"data\":" + bytes_json(chunk) + ",\"last\":" + json_bool(last) + "}");
    if (finish(resp))
      return rec.lines();
    REQUIRE((resp.data[0] & 0xE0) == 0x20);
    REQUIRE(((resp.data[0] >> 4) & 1) == (toggle ? 1 : 0));
    toggle = !toggle;
  }
  rec.add("result", "{}");
  return rec.lines();
}

std::vector<uint8_t> text(const char *s) {
  return std::vector<uint8_t>(s, s + std::char_traits<char>::length(s));
}

std::vector<Line> conversations() {
  SimulatedDs402Node::Config cfg;
  cfg.node_id = kNode;
  SimulatedDs402Node node(cfg);
  std::vector<Line> all;
  auto add = [&](const std::vector<Line> &lines) {
    all.insert(all.end(), lines.begin(), lines.end());
  };
  add(upload(node, "upload u8 (error register)", 0x1001, 0));
  add(upload(node, "upload u16 (heartbeat time)", 0x1017, 0));
  add(upload(node, "upload u32 (device type)", 0x1000, 0));
  add(upload(node, "upload a segmented string (device name)", 0x1008, 0));
  add(upload(node, "upload a missing object", 0x5555, 0));
  add(upload(node, "upload a missing subindex", 0x1018, 0x7F));
  add(upload(node, "upload declined, larger than maxBytes", 0x1008, 0, 8));
  add(download(node, "download 1 byte", 0x2000, 0, {0}));
  add(download(node, "download 2 bytes", 0x1017, 0, {0xFA, 0x00}));
  add(download(node, "download 3 bytes", 0x2002, 0, text("abc")));
  add(download(node, "download 4 bytes", 0x1005, 0, {0x80, 0x00, 0x00, 0x00}));
  add(upload(node, "upload the 3-byte string back", 0x2002, 0));
  add(download(node, "download 14 bytes (two full segments)", 0x2002, 0, text("fourteen bytes")));
  add(download(node, "download 22 bytes (four segments)", 0x2002, 0,
               text("hello, simulated world")));
  add(upload(node, "upload the 22-byte string back", 0x2002, 0));
  add(download(node, "download to a read-only object", 0x1000, 0, {1, 2, 3, 4}));
  add(download(node, "download a value too long", 0x1017, 0, {1, 2, 3}));
  return all;
}

std::string line_text(const Line &l) {
  return l.conversation + "\t" + l.kind + "\t" + l.hex + "\t" + l.json;
}
} // namespace

TEST_CASE("the conversations exercise every SDO phase and the results the panel sees") {
  const auto all = conversations();
  auto count = [&](const std::string &needle) {
    return std::count_if(all.begin(), all.end(),
                         [&](const Line &l) { return l.json.find(needle) != std::string::npos; });
  };
  CHECK(count("\"response\":\"upload\",\"expedited\":true") >= 4);
  CHECK(count("\"response\":\"upload\",\"expedited\":false") >= 3);
  CHECK(count("\"response\":\"uploadSegment\"") >= 4);
  CHECK(count("\"response\":\"downloadSegment\"") >= 6);
  CHECK(count("\"response\":\"abort\"") >= 4);
  CHECK(count("\"request\":\"abort\"") == 1);
  // the strings written by segmented download read back exactly
  CHECK(count("{\"data\":" + bytes_json(text("hello, simulated world")) + "}") == 1);
}

TEST_CASE("the committed vectors file matches these conversations") {
  std::ifstream in(kVectorsFile);
  REQUIRE_MESSAGE(in.good(), "run from components/canopen/can_bridge_example/test (ctest does)");
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);)
    if (!line.empty() && line[0] != '#')
      lines.push_back(line);
  const auto all = conversations();
  REQUIRE_MESSAGE(lines.size() == all.size(), kVectorsFile, " is stale: regenerate it");
  for (size_t i = 0; i < all.size(); i++) {
    CAPTURE(all[i].conversation);
    CHECK(lines[i] == line_text(all[i]));
  }
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  std::ofstream out(kVectorsFile);
  REQUIRE(out.good());
  out << "# SDO conversations with the simulated DS402 node, written by sdo_vectors_host_test\n"
         "# (\"generate the vectors file\"); edit the conversations there, not this file. Checked\n"
         "# by that test and by components/canopen/web/test/sdo_codec_test.js.\n"
         "# conversation\tcall|c2s|s2c|result\tCAN data (hex)\tJSON\n";
  for (const auto &l : conversations())
    out << line_text(l) << "\n";
}
