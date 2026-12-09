#pragma once

// Wire protocol of the Control Lab: lets a host (the hosted control_lab.html
// web app, or any other client) see and change an espp::ControlLoop running ON
// the device -- its controller and gains, its reference, its simulated plant
// and a disturbance on it -- and run, stop and reset it. The loop's signals
// stream on a separate espp::Telemetry module (its id is in STATE), so the
// Serial Plotter can plot them too.
//
// Framed with the espp stream_frame v2 codec and routed by an espp::Dispatcher
// on MODULE ID 12 (kModuleId). Host->device requests use type 0x1X; the
// device->host replies use 0x9X (their high bit is the frame reply flag). All
// multi-byte fields are little-endian; f32 is an IEEE-754 single (an unlimited
// plant input limit is +/- infinity).
//
//   GET_STATE       0x10  (no payload)                       -> STATE
//   SET_CONTROLLER  0x11  ControllerConfig                   -> STATE
//   SET_REFERENCE   0x12  Reference                          -> STATE
//   SET_PLANT       0x13  PlantModel + its signals (simulated plants only) -> STATE
//   SET_DISTURBANCE 0x14  [value f32] (simulated plants only)-> STATE
//   SET_RUNNING     0x15  [running u8]                       -> STATE
//   RESET           0x16  (no payload): time 0, at rest      -> STATE
//
//   STATE 0x90: [flags u8: bit0 simulated, bit1 running][period f32][time f32]
//               [telemetry_module u8 (0xFF: none)][disturbance f32]
//               ControllerConfig Reference
//               [input name][input unit][output name][output unit] (each [len u8][utf8])
//               PlantModel (order 0 and no effects for real hardware)
//   ERROR 0x91: [request_type u8][code u32][utf8 message]
//
//   ControllerConfig: [type u8][pid: kp ki kd integrator_min integrator_max output_min output_max]
//                     [adrc_first_order: b0 controller_bandwidth observer_bandwidth output_min
//                     output_max] [adrc_second_order: the same]                       (all f32)
//   Reference:        [waveform u8][offset f32][amplitude f32][period f32][delay f32]
//   PlantModel:       [order u8 n][A f32 x n*n, row-major][B f32 x n][C f32 x n][D f32]
//                     [input_min f32][input_max f32][input_rate_limit f32][deadband f32]
//                     [delay f32][noise f32][quantization f32][seed u32]
//   SET_PLANT:        PlantModel [input name][input unit][output name][output unit]: the
//                     plant's signals (a plant spec's "input" / "output"); a signal whose
//                     name and unit are both empty keeps the loop's current one
//
// This header is standard-library only (host-testable, see
// test/control_loop_protocol_host_test.cpp); espp::ControlLoopService
// (control_loop_service.hpp) implements the device side, the web app the host
// side (checked against the same vectors).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "control_loop_types.hpp"

namespace espp::control_loop_protocol {

using control_loop::AdrcParams;
using control_loop::ControllerConfig;
using control_loop::ControllerType;
using control_loop::PidParams;
using control_loop::Reference;
using control_loop::Waveform;

/// Default dispatcher module id of the Control Lab protocol (a routing key).
static constexpr uint8_t kModuleId = 12;
/// Protocol identifier advertised through discovery.
static constexpr const char *kProtocol = "espp.control_loop";
/// Protocol version advertised through discovery.
static constexpr uint16_t kProtocolVersion = 1;
/// The highest plant order the protocol carries (espp::Plant::kMaxOrder).
static constexpr uint8_t kMaxPlantOrder = 16;
/// STATE's telemetry_module when the loop has no telemetry.
static constexpr uint8_t kNoTelemetry = 0xFF;

/// Host -> device requests (0x1X).
enum class Request : uint8_t {
  GetState = 0x10,       ///< (no payload)
  SetController = 0x11,  ///< ControllerConfig
  SetReference = 0x12,   ///< Reference
  SetPlant = 0x13,       ///< SetPlant: a PlantModel and its signals (simulated plants only)
  SetDisturbance = 0x14, ///< [value f32] (simulated plants only)
  SetRunning = 0x15,     ///< [running u8]
  Reset = 0x16,          ///< (no payload)
};

/// Device -> host replies (0x9X: reply flag set).
enum class Reply : uint8_t {
  State = 0x90, ///< the loop's state (see State)
  Error = 0x91, ///< [request_type u8][code u32][utf8 message]
};

/// ERROR codes.
enum class ErrorCode : uint32_t {
  BadPayload = 1,   ///< the payload is malformed (size, enum value)
  InvalidValue = 2, ///< a value is out of range (the loop refused it)
  NotSimulated = 3, ///< a simulated-plant request on a loop with real hardware
  UnknownRequest = 4,
};

/// A simulated plant on the wire: the state-space model and effects of
/// espp::Plant::Config.
struct PlantModel {
  std::vector<float> a{}; ///< n x n, row-major
  std::vector<float> b{}; ///< n
  std::vector<float> c{}; ///< n
  float d{0.0f};
  float input_min{-std::numeric_limits<float>::infinity()};
  float input_max{std::numeric_limits<float>::infinity()};
  float input_rate_limit{0.0f};
  float deadband{0.0f};
  float delay{0.0f};
  float noise{0.0f};
  float quantization{0.0f};
  uint32_t seed{1};
  bool operator==(const PlantModel &) const = default;
};

/// A plant signal's name and unit.
struct Signal {
  std::string name{};
  std::string unit{};
  bool operator==(const Signal &) const = default;
};

/// STATE.
struct State {
  bool simulated{true};
  bool running{true};
  float period{0.001f};
  float time{0.0f};
  uint8_t telemetry_module{kNoTelemetry};
  float disturbance{0.0f};
  ControllerConfig controller{};
  Reference reference{};
  Signal input{};
  Signal output{};
  PlantModel plant{};
  bool operator==(const State &) const = default;
};

// ---- little-endian helpers -----------------------------------------------------

inline void put_u8(std::vector<uint8_t> &out, uint8_t v) { out.push_back(v); }
inline void put_u32(std::vector<uint8_t> &out, uint32_t v) {
  for (int i = 0; i < 4; i++)
    out.push_back(static_cast<uint8_t>(v >> (8 * i)));
}
inline void put_f32(std::vector<uint8_t> &out, float v) {
  uint32_t bits;
  std::memcpy(&bits, &v, sizeof(bits));
  put_u32(out, bits);
}
inline void put_str(std::vector<uint8_t> &out, std::string_view s) {
  const size_t n = s.size() > 255 ? 255 : s.size();
  out.push_back(static_cast<uint8_t>(n));
  out.insert(out.end(), s.begin(), s.begin() + static_cast<std::ptrdiff_t>(n));
}

/// Reads fields in order; any read past the end marks it failed.
class Reader {
public:
  explicit Reader(std::span<const uint8_t> data)
      : data_(data) {}
  bool ok() const { return ok_; }
  /// Mark the payload malformed (a value no message can carry).
  void fail() { ok_ = false; }
  bool done() const { return ok_ && pos_ == data_.size(); }
  uint8_t u8() {
    if (!need(1))
      return 0;
    return data_[pos_++];
  }
  uint32_t u32() {
    if (!need(4))
      return 0;
    uint32_t v = 0;
    for (int i = 0; i < 4; i++)
      v |= static_cast<uint32_t>(data_[pos_++]) << (8 * i);
    return v;
  }
  float f32() {
    const uint32_t bits = u32();
    float v;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
  }
  std::string str() {
    const size_t n = u8();
    if (!need(n))
      return {};
    std::string s(reinterpret_cast<const char *>(data_.data() + pos_), n);
    pos_ += n;
    return s;
  }

private:
  bool need(size_t n) {
    if (!ok_ || data_.size() - pos_ < n)
      ok_ = false;
    return ok_;
  }
  std::span<const uint8_t> data_;
  size_t pos_{0};
  bool ok_{true};
};

// ---- field groups --------------------------------------------------------------

inline void put_pid(std::vector<uint8_t> &out, const PidParams &p) {
  for (float v : {p.kp, p.ki, p.kd, p.integrator_min, p.integrator_max, p.output_min, p.output_max})
    put_f32(out, v);
}
inline PidParams read_pid(Reader &r) {
  PidParams p;
  p.kp = r.f32();
  p.ki = r.f32();
  p.kd = r.f32();
  p.integrator_min = r.f32();
  p.integrator_max = r.f32();
  p.output_min = r.f32();
  p.output_max = r.f32();
  return p;
}
inline void put_adrc(std::vector<uint8_t> &out, const AdrcParams &p) {
  for (float v : {p.b0, p.controller_bandwidth, p.observer_bandwidth, p.output_min, p.output_max})
    put_f32(out, v);
}
inline AdrcParams read_adrc(Reader &r) {
  AdrcParams p;
  p.b0 = r.f32();
  p.controller_bandwidth = r.f32();
  p.observer_bandwidth = r.f32();
  p.output_min = r.f32();
  p.output_max = r.f32();
  return p;
}
inline void put_controller(std::vector<uint8_t> &out, const ControllerConfig &c) {
  put_u8(out, static_cast<uint8_t>(c.type));
  put_pid(out, c.pid);
  put_adrc(out, c.adrc_first_order);
  put_adrc(out, c.adrc_second_order);
}
inline ControllerConfig read_controller(Reader &r) {
  ControllerConfig c;
  const uint8_t type = r.u8();
  if (type > control_loop::kMaxControllerType)
    r.fail();
  c.type = static_cast<ControllerType>(type);
  c.pid = read_pid(r);
  c.adrc_first_order = read_adrc(r);
  c.adrc_second_order = read_adrc(r);
  return c;
}
inline void put_reference(std::vector<uint8_t> &out, const Reference &ref) {
  put_u8(out, static_cast<uint8_t>(ref.waveform));
  for (float v : {ref.offset, ref.amplitude, ref.period, ref.delay})
    put_f32(out, v);
}
inline Reference read_reference(Reader &r) {
  Reference ref;
  const uint8_t waveform = r.u8();
  if (waveform > control_loop::kMaxWaveform)
    r.fail();
  ref.waveform = static_cast<Waveform>(waveform);
  ref.offset = r.f32();
  ref.amplitude = r.f32();
  ref.period = r.f32();
  ref.delay = r.f32();
  return ref;
}
inline void put_plant(std::vector<uint8_t> &out, const PlantModel &p) {
  const size_t n = p.b.size();
  put_u8(out, static_cast<uint8_t>(n));
  for (float v : p.a)
    put_f32(out, v);
  for (float v : p.b)
    put_f32(out, v);
  for (float v : p.c)
    put_f32(out, v);
  for (float v : {p.d, p.input_min, p.input_max, p.input_rate_limit, p.deadband, p.delay, p.noise,
                  p.quantization})
    put_f32(out, v);
  put_u32(out, p.seed);
}
inline PlantModel read_plant(Reader &r) {
  PlantModel p;
  const size_t n = r.u8();
  if (n > kMaxPlantOrder) {
    r.fail();
    return p;
  }
  p.a.resize(n * n);
  p.b.resize(n);
  p.c.resize(n);
  auto f32 = [&r] { return r.f32(); };
  std::generate(p.a.begin(), p.a.end(), f32);
  std::generate(p.b.begin(), p.b.end(), f32);
  std::generate(p.c.begin(), p.c.end(), f32);
  p.d = r.f32();
  p.input_min = r.f32();
  p.input_max = r.f32();
  p.input_rate_limit = r.f32();
  p.deadband = r.f32();
  p.delay = r.f32();
  p.noise = r.f32();
  p.quantization = r.f32();
  p.seed = r.u32();
  return p;
}

// ---- messages ------------------------------------------------------------------

/// SET_CONTROLLER payload.
inline std::vector<uint8_t> encode_set_controller(const ControllerConfig &c) {
  std::vector<uint8_t> out;
  put_controller(out, c);
  return out;
}
/// Decode SET_CONTROLLER (nullopt: malformed or an unknown controller type).
inline std::optional<ControllerConfig> decode_set_controller(std::span<const uint8_t> payload) {
  Reader r(payload);
  auto c = read_controller(r);
  if (!r.done())
    return std::nullopt;
  return c;
}

/// SET_REFERENCE payload.
inline std::vector<uint8_t> encode_set_reference(const Reference &ref) {
  std::vector<uint8_t> out;
  put_reference(out, ref);
  return out;
}
/// Decode SET_REFERENCE (nullopt: malformed or an unknown waveform).
inline std::optional<Reference> decode_set_reference(std::span<const uint8_t> payload) {
  Reader r(payload);
  auto ref = read_reference(r);
  if (!r.done())
    return std::nullopt;
  return ref;
}

/// SET_PLANT: the plant, and the names / units of its signals (both empty: keep the loop's).
struct SetPlant {
  PlantModel plant{};
  Signal input{};
  Signal output{};
  bool operator==(const SetPlant &) const = default;
};

/// SET_PLANT payload.
inline std::vector<uint8_t> encode_set_plant(const PlantModel &p, const Signal &input = {},
                                             const Signal &output = {}) {
  std::vector<uint8_t> out;
  put_plant(out, p);
  put_str(out, input.name);
  put_str(out, input.unit);
  put_str(out, output.name);
  put_str(out, output.unit);
  return out;
}
/// Decode SET_PLANT (nullopt: malformed, or an order above kMaxPlantOrder).
inline std::optional<SetPlant> decode_set_plant(std::span<const uint8_t> payload) {
  Reader r(payload);
  SetPlant s;
  s.plant = read_plant(r);
  s.input.name = r.str();
  s.input.unit = r.str();
  s.output.name = r.str();
  s.output.unit = r.str();
  if (!r.done())
    return std::nullopt;
  return s;
}

/// SET_DISTURBANCE payload.
inline std::vector<uint8_t> encode_set_disturbance(float value) {
  std::vector<uint8_t> out;
  put_f32(out, value);
  return out;
}
/// Decode SET_DISTURBANCE.
inline std::optional<float> decode_set_disturbance(std::span<const uint8_t> payload) {
  Reader r(payload);
  const float v = r.f32();
  if (!r.done())
    return std::nullopt;
  return v;
}

/// SET_RUNNING payload.
inline std::vector<uint8_t> encode_set_running(bool running) {
  return {static_cast<uint8_t>(running ? 1 : 0)};
}
/// Decode SET_RUNNING (any non-zero byte runs).
inline std::optional<bool> decode_set_running(std::span<const uint8_t> payload) {
  if (payload.size() != 1)
    return std::nullopt;
  return payload[0] != 0;
}

/// STATE payload.
inline std::vector<uint8_t> encode_state(const State &s) {
  std::vector<uint8_t> out;
  put_u8(out, static_cast<uint8_t>((s.simulated ? 1 : 0) | (s.running ? 2 : 0)));
  put_f32(out, s.period);
  put_f32(out, s.time);
  put_u8(out, s.telemetry_module);
  put_f32(out, s.disturbance);
  put_controller(out, s.controller);
  put_reference(out, s.reference);
  put_str(out, s.input.name);
  put_str(out, s.input.unit);
  put_str(out, s.output.name);
  put_str(out, s.output.unit);
  put_plant(out, s.plant);
  return out;
}
/// Decode STATE (the host side; nullopt when malformed).
inline std::optional<State> decode_state(std::span<const uint8_t> payload) {
  Reader r(payload);
  State s;
  const uint8_t flags = r.u8();
  s.simulated = flags & 1;
  s.running = flags & 2;
  s.period = r.f32();
  s.time = r.f32();
  s.telemetry_module = r.u8();
  s.disturbance = r.f32();
  s.controller = read_controller(r);
  s.reference = read_reference(r);
  s.input.name = r.str();
  s.input.unit = r.str();
  s.output.name = r.str();
  s.output.unit = r.str();
  s.plant = read_plant(r);
  if (!r.done())
    return std::nullopt;
  return s;
}

/// ERROR payload.
inline std::vector<uint8_t> encode_error(uint8_t request_type, ErrorCode code,
                                         std::string_view message) {
  std::vector<uint8_t> out;
  put_u8(out, request_type);
  put_u32(out, static_cast<uint32_t>(code));
  out.insert(out.end(), message.begin(), message.end());
  return out;
}

/// The loop's signals as they stream on the telemetry module: the channel
/// names for a controller type, in sample order.
inline std::vector<std::string> telemetry_channels(ControllerType type) {
  std::vector<std::string> ch = {"reference", "measurement", "output", "error"};
  switch (type) {
  case ControllerType::Pid:
    ch.insert(ch.end(), {"p", "i", "d"});
    break;
  case ControllerType::AdrcFirstOrder:
    ch.insert(ch.end(), {"z1 (output estimate)", "z2 (disturbance estimate)"});
    break;
  case ControllerType::AdrcSecondOrder:
    ch.insert(ch.end(),
              {"z1 (output estimate)", "z2 (rate estimate)", "z3 (disturbance estimate)"});
    break;
  case ControllerType::OpenLoop:
    break;
  }
  ch.insert(ch.end(), {"plant output", "disturbance"});
  return ch;
}

} // namespace espp::control_loop_protocol
