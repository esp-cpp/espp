// Host tests of espp::ControlLoop, espp::ControlLoopService and the Control
// Lab wire protocol (control_loop_protocol.hpp), whose golden vectors
// (control_loop_vectors.txt) the web app's codec is checked against
// (components/control_loop/web/test/control_lab_codec_test.js). From the
// repository root:
//
//   ./run_host_tests.sh control_loop

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "control_loop.hpp"
#include "control_loop_protocol.hpp"
#include "control_loop_service.hpp"
#include "golden_vectors.hpp"
#include "virtual_control_loop.hpp"

using espp::ControlLoop;
using espp::ControlLoopService;
using espp::Plant;
using namespace espp::control_loop;
namespace proto = espp::control_loop_protocol;

namespace {

ControlLoop::Config sim(Plant::Model model, const ControllerConfig &controller = {},
                        const Reference &reference = {}) {
  return {.period = 0.001f,
          .controller = controller,
          .reference = reference,
          .plant = {.model = std::move(model)},
          .log_level = espp::Logger::Verbosity::NONE};
}

ControlLoop::Sample run(ControlLoop &loop, float seconds) {
  ControlLoop::Sample s;
  const int steps = static_cast<int>(std::lround(seconds / loop.period()));
  for (int i = 0; i < steps; i++)
    s = loop.step();
  return s;
}

// a device-side service on a captured byte stream, decoding what it sends
struct Harness {
  std::vector<espp::stream_frame::Frame> frames;
  espp::stream_frame::StreamParser parser;
  ControlLoopService service;
  explicit Harness(ControlLoop &loop)
      : service(loop, {.send = [this](std::span<const uint8_t> b) { take(b); },
                       .log_level = espp::Logger::Verbosity::NONE}) {}
  void take(std::span<const uint8_t> bytes) {
    auto fs = parser.feed(bytes);
    frames.insert(frames.end(), std::make_move_iterator(fs.begin()),
                  std::make_move_iterator(fs.end()));
  }
  espp::stream_frame::Frame request(proto::Request type, std::vector<uint8_t> payload = {}) {
    frames.clear();
    service.handle({.flags = espp::stream_frame::make_flags(false),
                    .module = proto::kModuleId,
                    .type = static_cast<uint8_t>(type),
                    .payload = std::move(payload)});
    // (the send callback fills `frames`: cppcheck cannot see through it)
    // cppcheck-suppress knownConditionTrueFalse
    REQUIRE(frames.size() == 1);
    // cppcheck-suppress containerOutOfBounds
    return frames[0];
  }
  proto::State state(proto::Request type, std::vector<uint8_t> payload = {}) {
    const auto f = request(type, std::move(payload));
    REQUIRE(f.type == static_cast<uint8_t>(proto::Reply::State));
    const auto s = proto::decode_state(f.payload);
    REQUIRE(s.has_value());
    return *s;
  }
  uint32_t error_code(proto::Request type, std::vector<uint8_t> payload = {}) {
    const auto f = request(type, std::move(payload));
    REQUIRE(f.type == static_cast<uint8_t>(proto::Reply::Error));
    REQUIRE(f.payload.size() >= 5);
    CHECK(f.payload[0] == static_cast<uint8_t>(type));
    return espp::stream_frame::get_u32(std::span<const uint8_t>(f.payload).subspan(1, 4));
  }
};

} // namespace

TEST_CASE("the reference waveforms") {
  Reference r{
      .waveform = Waveform::Square, .offset = 1, .amplitude = 2, .period = 2, .delay = 0.5f};
  CHECK(r.value_at(0.4f) == 1.0f);
  CHECK(r.value_at(0.6f) == 3.0f);
  CHECK(r.value_at(1.6f) == 1.0f);
  CHECK(r.value_at(2.6f) == 3.0f);
  r.waveform = Waveform::Step;
  CHECK(r.value_at(0.4f) == 1.0f);
  CHECK(r.value_at(100.0f) == 3.0f);
  r.waveform = Waveform::Sine;
  CHECK(r.value_at(0.5f + 0.5f) == doctest::Approx(3.0f));
  CHECK(r.value_at(0.5f + 1.5f) == doctest::Approx(-1.0f));
  r.waveform = Waveform::Triangle;
  CHECK(r.value_at(0.5f + 0.5f) == doctest::Approx(2.0f));
  CHECK(r.value_at(0.5f + 1.0f) == doctest::Approx(3.0f));
  CHECK(r.value_at(0.5f + 1.5f) == doctest::Approx(2.0f));
  r.waveform = Waveform::Constant;
  CHECK(r.value_at(5.0f) == 1.0f);
  CHECK_FALSE(Reference{.period = 0}.is_valid());
  CHECK_FALSE(Reference{.delay = -1}.is_valid());
}

TEST_CASE("a PID loop tracks a step on a simulated first-order plant") {
  ControlLoop loop(sim(Plant::Model::first_order(2.0f, 0.5f),
                       {.type = ControllerType::Pid,
                        .pid = {.kp = 2,
                                .ki = 8,
                                .kd = 0,
                                .integrator_min = -10,
                                .integrator_max = 10,
                                .output_min = -10,
                                .output_max = 10}},
                       {.waveform = Waveform::Step, .offset = 0, .amplitude = 1, .delay = 0.1f}));
  REQUIRE(loop.simulated());
  const auto s = run(loop, 3.0f);
  CHECK(s.time == doctest::Approx(3.0f).epsilon(1e-4));
  CHECK(s.reference == 1.0f);
  CHECK(s.measurement == doctest::Approx(1.0f).epsilon(1e-3));
  // at steady state the integrator holds the output (1 / gain 2) and p ~ 0
  CHECK(s.terms[1] == doctest::Approx(0.5f).epsilon(1e-2));
  CHECK(std::abs(s.terms[0]) < 1e-2f);
  CHECK(s.output == doctest::Approx(0.5f).epsilon(1e-2));
}

TEST_CASE("a reference starts when it is set, so setting a step again steps again") {
  const Reference step{.waveform = Waveform::Step, .offset = 0, .amplitude = 1, .delay = 0.1f};
  ControlLoop loop(sim(Plant::Model::first_order(1.0f, 0.1f), {}, step));
  CHECK(run(loop, 0.05f).reference == 0.0f);
  CHECK(run(loop, 1.0f).reference == 1.0f);
  // a constant in between, then the step again: offset for `delay`, then the step
  REQUIRE(loop.set_reference({.waveform = Waveform::Constant, .offset = 0.5f}));
  CHECK(run(loop, 0.5f).reference == 0.5f);
  REQUIRE(loop.set_reference(step));
  CHECK(run(loop, 0.05f).reference == 0.0f);
  CHECK(run(loop, 0.1f).reference == 1.0f);
  // the same step set again steps again
  REQUIRE(loop.set_reference(step));
  CHECK(run(loop, 0.05f).reference == 0.0f);
  CHECK(run(loop, 0.1f).reference == 1.0f);
  // a periodic reference starts at its first half-period: a square is high
  // for half a period from `delay` after it is set, wherever the loop clock is
  REQUIRE(loop.set_reference(
      {.waveform = Waveform::Square, .offset = 0, .amplitude = 1, .period = 1, .delay = 0}));
  CHECK(run(loop, 0.25f).reference == 1.0f);
  CHECK(run(loop, 0.5f).reference == 0.0f);
  // reset restarts the reference with the clock
  REQUIRE(loop.set_reference(step));
  run(loop, 1.0f);
  loop.reset();
  CHECK(run(loop, 0.05f).reference == 0.0f);
}

TEST_CASE("first- and second-order ADRC track the step too") {
  {
    ControlLoop loop(sim(Plant::Model::first_order(2.0f, 0.5f),
                         {.type = ControllerType::AdrcFirstOrder,
                          .adrc_first_order = {.b0 = 4,
                                               .controller_bandwidth = 10,
                                               .observer_bandwidth = 40,
                                               .output_min = -10,
                                               .output_max = 10}},
                         {.waveform = Waveform::Step, .amplitude = 1}));
    const auto s = run(loop, 3.0f);
    CHECK(s.measurement == doctest::Approx(1.0f).epsilon(1e-2));
    CHECK(s.terms[0] == doctest::Approx(1.0f).epsilon(2e-2)); // z1 estimates the output
  }
  {
    ControlLoop loop(sim(Plant::Model::mass_spring_damper(1.0f, 1.0f, 0.0f),
                         {.type = ControllerType::AdrcSecondOrder,
                          .adrc_second_order = {.b0 = 1,
                                                .controller_bandwidth = 5,
                                                .observer_bandwidth = 20,
                                                .output_min = -50,
                                                .output_max = 50}},
                         {.waveform = Waveform::Step, .amplitude = 1}));
    const auto s = run(loop, 5.0f);
    CHECK(s.measurement == doctest::Approx(1.0f).epsilon(2e-2));
  }
}

TEST_CASE("open loop applies the reference and a disturbance enters the plant") {
  ControlLoop loop(sim(Plant::Model::first_order(2.0f, 0.1f), {.type = ControllerType::OpenLoop},
                       {.waveform = Waveform::Constant, .offset = 1.5f}));
  auto s = run(loop, 2.0f);
  CHECK(s.output == 1.5f);
  CHECK(s.measurement == doctest::Approx(3.0f).epsilon(1e-4));
  REQUIRE(loop.set_disturbance(-0.5f));
  s = run(loop, 2.0f);
  CHECK(s.disturbance == -0.5f);
  CHECK(s.measurement == doctest::Approx(2.0f).epsilon(1e-4));
  CHECK_FALSE(loop.set_disturbance(std::numeric_limits<float>::quiet_NaN()));
}

TEST_CASE("a stopped loop holds still; reset goes back to rest") {
  ControlLoop loop(sim(Plant::Model::first_order(1.0f, 0.1f)));
  run(loop, 1.0f);
  loop.set_running(false);
  const auto held = loop.step();
  CHECK(loop.step().time == held.time);
  CHECK_FALSE(loop.running());
  loop.reset();
  CHECK(loop.time() == 0.0f);
  loop.set_running(true);
  CHECK(loop.step().time == doctest::Approx(0.001f));
}

TEST_CASE("switching controllers keeps each one's parameters; invalid ones are refused") {
  ControlLoop loop(sim(Plant::Model::first_order(1.0f, 0.1f)));
  auto c = loop.controller();
  c.pid.kp = 3;
  c.adrc_first_order.b0 = 7;
  c.type = ControllerType::AdrcFirstOrder;
  REQUIRE(loop.set_controller(c));
  CHECK(loop.controller().pid.kp == 3);
  CHECK(loop.controller().adrc_first_order.b0 == 7);
  auto bad = c;
  bad.adrc_first_order.observer_bandwidth = 0;
  CHECK_FALSE(loop.set_controller(bad));
  CHECK(loop.controller() == c);
  // the parameters of a type not in use are not checked
  auto unused = c;
  unused.pid.output_min = 5;
  unused.pid.output_max = -5;
  CHECK(loop.set_controller(unused));
}

TEST_CASE("a loop on real hardware calls measure and actuate") {
  float plant_y = 0.0f, applied = 0.0f;
  ControlLoop loop({.period = 0.01f,
                    .controller = {.type = ControllerType::Pid, .pid = {.kp = 0.5f}},
                    .reference = {.waveform = Waveform::Constant, .offset = 2},
                    .measure = [&] { return plant_y; },
                    .actuate = [&](float u) { applied = u; },
                    .log_level = espp::Logger::Verbosity::NONE});
  CHECK_FALSE(loop.simulated());
  CHECK_FALSE(loop.plant().has_value());
  plant_y = 1.0f;
  const auto s = loop.step();
  CHECK(applied == doctest::Approx(0.5f)); // kp (2 - 1), clamped to output_max 1
  CHECK(s.measurement == 1.0f);
  CHECK_FALSE(loop.set_plant({.model = Plant::Model::first_order(1, 1)}));
  CHECK_FALSE(loop.set_disturbance(1.0f));
  loop.set_running(false);
  CHECK(applied == 0.0f); // stopping a real plant zeroes its input
}

TEST_CASE("the service answers every request with STATE") {
  ControlLoop loop(sim(Plant::Model::first_order(2.0f, 0.5f)));
  Harness h(loop);
  auto s = h.state(proto::Request::GetState);
  CHECK(s.simulated);
  CHECK(s.running);
  CHECK(s.telemetry_module == espp::Telemetry::kModule);
  CHECK(s.plant.b.size() == 1);
  CHECK(std::isinf(s.plant.input_max));

  auto c = s.controller;
  c.type = ControllerType::AdrcFirstOrder;
  s = h.state(proto::Request::SetController, proto::encode_set_controller(c));
  CHECK(s.controller == c);

  Reference ref{
      .waveform = Waveform::Sine, .offset = 1, .amplitude = 0.5f, .period = 4, .delay = 0};
  s = h.state(proto::Request::SetReference, proto::encode_set_reference(ref));
  CHECK(s.reference == ref);

  auto plant = ControlLoopService::to_wire(
      {.model = Plant::Model::dc_motor(0.01f, 0.1f, 0.01f, 1, 0.5f), .effects = {.noise = 0.1f}});
  s = h.state(proto::Request::SetPlant, proto::encode_set_plant(plant));
  CHECK(s.plant == plant);
  CHECK(s.output.name == "output"); // an unnamed plant keeps the loop's signal names
  s = h.state(proto::Request::SetPlant,
              proto::encode_set_plant(plant, {"voltage", "V"}, {"position", "rad"}));
  CHECK(s.input == proto::Signal{"voltage", "V"});
  CHECK(s.output == proto::Signal{"position", "rad"});
  s = h.state(proto::Request::SetPlant, proto::encode_set_plant(plant, {}, {"angle", ""}));
  CHECK(s.input == proto::Signal{"voltage", "V"}); // kept
  CHECK(s.output == proto::Signal{"angle", ""});

  s = h.state(proto::Request::SetDisturbance, proto::encode_set_disturbance(0.25f));
  CHECK(s.disturbance == 0.25f);
  s = h.state(proto::Request::SetRunning, proto::encode_set_running(false));
  CHECK_FALSE(s.running);
  run(loop, 0.5f);
  s = h.state(proto::Request::Reset);
  CHECK(s.time == 0.0f);
}

TEST_CASE("the service reports malformed and invalid requests") {
  ControlLoop loop(sim(Plant::Model::first_order(2.0f, 0.5f)));
  Harness h(loop);
  using E = proto::ErrorCode;
  CHECK(h.error_code(proto::Request::GetState, {1}) == static_cast<uint32_t>(E::BadPayload));
  auto c = proto::encode_set_controller({});
  c[0] = 9; // unknown controller type
  CHECK(h.error_code(proto::Request::SetController, c) == static_cast<uint32_t>(E::BadPayload));
  c = proto::encode_set_controller({});
  c.pop_back();
  CHECK(h.error_code(proto::Request::SetController, c) == static_cast<uint32_t>(E::BadPayload));
  ControllerConfig bad{.type = ControllerType::Pid, .pid = {.output_min = 1, .output_max = 1}};
  CHECK(h.error_code(proto::Request::SetController, proto::encode_set_controller(bad)) ==
        static_cast<uint32_t>(E::InvalidValue));
  CHECK(h.error_code(proto::Request::SetReference, proto::encode_set_reference({.period = -1})) ==
        static_cast<uint32_t>(E::InvalidValue));
  auto plant = proto::encode_set_plant({});
  plant[0] = 17; // above the highest order
  CHECK(h.error_code(proto::Request::SetPlant, plant) == static_cast<uint32_t>(E::BadPayload));
  CHECK(h.error_code(proto::Request::SetPlant, proto::encode_set_plant({.noise = -1})) ==
        static_cast<uint32_t>(E::InvalidValue));
  CHECK(h.error_code(static_cast<proto::Request>(0x1F)) ==
        static_cast<uint32_t>(E::UnknownRequest));

  float y = 0;
  ControlLoop hw({.measure = [&] { return y; },
                  .actuate = [&](float) {},
                  .log_level = espp::Logger::Verbosity::NONE});
  Harness hh(hw);
  CHECK(hh.error_code(proto::Request::SetPlant, proto::encode_set_plant({})) ==
        static_cast<uint32_t>(E::NotSimulated));
  CHECK(hh.error_code(proto::Request::SetDisturbance, proto::encode_set_disturbance(1)) ==
        static_cast<uint32_t>(E::NotSimulated));
}

TEST_CASE("samples stream on the telemetry module at the requested period") {
  ControlLoop loop(sim(Plant::Model::first_order(2.0f, 0.5f)));
  Harness h(loop);
  auto telemetry_frames = [&] {
    std::vector<espp::stream_frame::Frame> out;
    std::copy_if(h.frames.begin(), h.frames.end(), std::back_inserter(out),
                 [](const auto &f) { return f.module == espp::Telemetry::kModule; });
    return out;
  };
  // nothing streams until the host enables it
  for (int i = 0; i < 100; i++)
    h.service.on_sample(loop.step());
  CHECK(telemetry_frames().empty());
  // SET_STREAM on, every 10 ms
  h.service.telemetry().handle({.flags = espp::stream_frame::make_flags(false),
                                .module = espp::Telemetry::kModule,
                                .type = 0x02,
                                .payload = {1, 10, 0}});
  h.frames.clear();
  for (int i = 0; i < 100; i++)
    h.service.on_sample(loop.step());
  auto frames = telemetry_frames();
  CHECK(frames.size() == 10);
  // [timestamp u32][f32 x 9]: reference, measurement, output, error, p, i, d, plant output,
  // disturbance
  REQUIRE(frames.back().type == 0x82);
  CHECK(frames.back().payload.size() == 4 + 4 * 9);
  // a controller change resends the schema with the new channels
  auto c = loop.controller();
  c.type = ControllerType::OpenLoop;
  REQUIRE(loop.set_controller(c));
  h.frames.clear();
  for (int i = 0; i < 10; i++)
    h.service.on_sample(loop.step());
  frames = telemetry_frames();
  REQUIRE(frames.size() == 2);
  CHECK(frames[0].type == 0x81); // SCHEMA
  CHECK(frames[1].payload.size() == 4 + 4 * 6);
  // a stopped loop streams nothing new
  loop.set_running(false);
  h.frames.clear();
  for (int i = 0; i < 50; i++)
    h.service.on_sample(loop.step());
  CHECK(telemetry_frames().empty());
}

TEST_CASE("the virtual device answers discovery and the protocol, and streams in simulated time") {
  espp::VirtualControlLoop device({});
  espp::stream_frame::StreamParser parser;
  auto request = [&](uint8_t module, uint8_t type, std::vector<uint8_t> payload = {}) {
    device.feed(espp::stream_frame::build_frame(false, module, type, payload));
    return parser.feed(device.take_output());
  };
  // discovery lists the Control Lab and its telemetry module
  auto frames = request(espp::Dispatcher::kDiscoveryModule, 0x00);
  REQUIRE(frames.size() == 1);
  const std::string listing(frames[0].payload.begin(), frames[0].payload.end());
  CHECK(listing.find(proto::kProtocol) != std::string::npos);
  CHECK(listing.find("espp.telemetry") != std::string::npos);
  // the state: the example's loop
  frames = request(proto::kModuleId, static_cast<uint8_t>(proto::Request::GetState));
  REQUIRE(frames.size() == 1);
  const auto s = proto::decode_state(frames[0].payload);
  REQUIRE(s.has_value());
  CHECK(s->simulated);
  CHECK(s->controller.type == ControllerType::Pid);
  CHECK(s->output.unit == "rad/s");
  CHECK(s->plant.b.size() == 2); // the DC motor's speed model
  // stream on (every 20 ms): 1 s of simulated time gives 50 samples
  request(espp::Telemetry::kModule, 0x02, {1, 20, 0});
  device.tick(std::chrono::milliseconds(1000));
  frames = parser.feed(device.take_output());
  const auto samples = std::count_if(frames.begin(), frames.end(), [](const auto &f) {
    return f.module == espp::Telemetry::kModule && f.type == 0x82;
  });
  CHECK(samples == 50);
  CHECK(device.loop().time() == doctest::Approx(1.0f).epsilon(1e-3));
  // the square wave's first half period: the PI loop is near the setpoint by 4.5 s
  device.tick(std::chrono::milliseconds(1500));
  device.take_output();
  const auto last = device.loop().last_sample();
  CHECK(last.reference == 0.5f);
  CHECK(last.measurement == doctest::Approx(0.5f).epsilon(0.05));
}

// ---------------------------------------------------------------------------
// Golden vectors: every message with its value as the web app's codec
// represents it (JSON). After a deliberate protocol change, regenerate the file
// from this directory with
//
//   control_loop_host_test --no-skip -tc="generate the vectors file"

namespace {

using espp::test::GoldenVector;
using espp::test::json_num;
using espp::test::json_str;

std::string jf(float v) {
  if (std::isinf(v))
    return "null"; // an unlimited plant input
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.9g", v);
  return buf;
}
std::string jarr(const std::vector<float> &v) {
  std::string out = "[";
  for (size_t i = 0; i < v.size(); i++)
    out += (i ? "," : "") + jf(v[i]);
  return out + "]";
}
std::string json_pid(const PidParams &p) {
  return "{\"kp\":" + jf(p.kp) + ",\"ki\":" + jf(p.ki) + ",\"kd\":" + jf(p.kd) +
         ",\"integrator_min\":" + jf(p.integrator_min) +
         ",\"integrator_max\":" + jf(p.integrator_max) + ",\"output_min\":" + jf(p.output_min) +
         ",\"output_max\":" + jf(p.output_max) + "}";
}
std::string json_adrc(const AdrcParams &p) {
  return "{\"b0\":" + jf(p.b0) + ",\"controller_bandwidth\":" + jf(p.controller_bandwidth) +
         ",\"observer_bandwidth\":" + jf(p.observer_bandwidth) +
         ",\"output_min\":" + jf(p.output_min) + ",\"output_max\":" + jf(p.output_max) + "}";
}
std::string json_controller(const ControllerConfig &c) {
  return "{\"type\":" + json_num(static_cast<int>(c.type)) + ",\"pid\":" + json_pid(c.pid) +
         ",\"adrc_first_order\":" + json_adrc(c.adrc_first_order) +
         ",\"adrc_second_order\":" + json_adrc(c.adrc_second_order) + "}";
}
std::string json_reference(const Reference &r) {
  return "{\"waveform\":" + json_num(static_cast<int>(r.waveform)) + ",\"offset\":" + jf(r.offset) +
         ",\"amplitude\":" + jf(r.amplitude) + ",\"period\":" + jf(r.period) +
         ",\"delay\":" + jf(r.delay) + "}";
}
std::string json_plant(const proto::PlantModel &p) {
  return "{\"a\":" + jarr(p.a) + ",\"b\":" + jarr(p.b) + ",\"c\":" + jarr(p.c) +
         ",\"d\":" + jf(p.d) + ",\"input_min\":" + jf(p.input_min) +
         ",\"input_max\":" + jf(p.input_max) + ",\"input_rate_limit\":" + jf(p.input_rate_limit) +
         ",\"deadband\":" + jf(p.deadband) + ",\"delay\":" + jf(p.delay) +
         ",\"noise\":" + jf(p.noise) + ",\"quantization\":" + jf(p.quantization) +
         ",\"seed\":" + json_num(p.seed) + "}";
}
std::string json_signal(const proto::Signal &s) {
  return "{\"name\":" + json_str(s.name) + ",\"unit\":" + json_str(s.unit) + "}";
}
std::string json_set_plant(const proto::PlantModel &p, const proto::Signal &in,
                           const proto::Signal &out) {
  std::string j = json_plant(p);
  j.pop_back(); // the closing brace
  return j + ",\"input\":" + json_signal(in) + ",\"output\":" + json_signal(out) + "}";
}
std::string json_state(const proto::State &s) {
  return std::string("{\"simulated\":") + (s.simulated ? "true" : "false") +
         ",\"running\":" + (s.running ? "true" : "false") + ",\"period\":" + jf(s.period) +
         ",\"time\":" + jf(s.time) + ",\"telemetry_module\":" + json_num(s.telemetry_module) +
         ",\"disturbance\":" + jf(s.disturbance) +
         ",\"controller\":" + json_controller(s.controller) +
         ",\"reference\":" + json_reference(s.reference) + ",\"input\":" + json_signal(s.input) +
         ",\"output\":" + json_signal(s.output) + ",\"plant\":" + json_plant(s.plant) + "}";
}

GoldenVector h2d(std::string name, proto::Request type, std::vector<uint8_t> payload,
                 std::string json) {
  return {std::move(name), false, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}
GoldenVector d2h(std::string name, proto::Reply type, std::vector<uint8_t> payload,
                 std::string json) {
  return {std::move(name), true, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}

std::vector<GoldenVector> vectors() {
  std::vector<GoldenVector> v;
  v.push_back(h2d("get state", proto::Request::GetState, {}, "{}"));
  v.push_back(h2d("reset", proto::Request::Reset, {}, "{}"));
  const ControllerConfig pid{.type = ControllerType::Pid,
                             .pid = {.kp = 2.5f,
                                     .ki = 8,
                                     .kd = 0.01f,
                                     .integrator_min = -6,
                                     .integrator_max = 6,
                                     .output_min = -12,
                                     .output_max = 12},
                             .adrc_first_order = {.b0 = 4,
                                                  .controller_bandwidth = 10,
                                                  .observer_bandwidth = 40,
                                                  .output_min = -12,
                                                  .output_max = 12},
                             .adrc_second_order = {.b0 = 1,
                                                   .controller_bandwidth = 5,
                                                   .observer_bandwidth = 20,
                                                   .output_min = -50,
                                                   .output_max = 50}};
  v.push_back(h2d("set controller pid", proto::Request::SetController,
                  proto::encode_set_controller(pid), json_controller(pid)));
  ControllerConfig adrc2 = pid;
  adrc2.type = ControllerType::AdrcSecondOrder;
  v.push_back(h2d("set controller adrc second order", proto::Request::SetController,
                  proto::encode_set_controller(adrc2), json_controller(adrc2)));
  ControllerConfig open = pid;
  open.type = ControllerType::OpenLoop;
  v.push_back(h2d("set controller open loop", proto::Request::SetController,
                  proto::encode_set_controller(open), json_controller(open)));
  for (const auto &[name, ref] : std::vector<std::pair<std::string, Reference>>{
           {"set reference step",
            {.waveform = Waveform::Step, .offset = 0, .amplitude = 1, .period = 2, .delay = 0.1f}},
           {"set reference square",
            {.waveform = Waveform::Square,
            .offset = -0.5f,
            .amplitude = 1.5f,
            .period = 4,
            .delay = 0}},
           {"set reference sine",
            {.waveform = Waveform::Sine,
            .offset = 1,
            .amplitude = 0.25f,
            .period = 0.5f,
            .delay = 1}},
           {"set reference triangle",
            {.waveform = Waveform::Triangle,
            .offset = 0,
            .amplitude = 2,
            .period = 3,
            .delay = 0.5f}},
           {"set reference constant",
            {.waveform = Waveform::Constant,
            .offset = 3.25f,
            .amplitude = 0,
            .period = 1,
            .delay = 0}}}) {
    v.push_back(h2d(name, proto::Request::SetReference, proto::encode_set_reference(ref),
                    json_reference(ref)));
  }
  const auto motor =
      ControlLoopService::to_wire({.model = Plant::Model::dc_motor(0.01f, 0.1f, 0.01f, 1, 0.5f),
                                   .effects = {.input_min = -12,
                                               .input_max = 12,
                                               .input_rate_limit = 100,
                                               .deadband = 0.2f,
                                               .delay = 0.002f,
                                               .noise = 0.01f,
                                               .quantization = 0.001f,
                                               .seed = 42}});
  const proto::Signal volts{"voltage", "V"}, speed{"speed", "rad/s"};
  v.push_back(h2d("set plant dc motor", proto::Request::SetPlant,
                  proto::encode_set_plant(motor, volts, speed),
                  json_set_plant(motor, volts, speed)));
  const auto first = ControlLoopService::to_wire({.model = Plant::Model::first_order(2, 0.5f)});
  v.push_back(h2d("set plant first order unlimited", proto::Request::SetPlant,
                  proto::encode_set_plant(first), json_set_plant(first, {}, {})));
  const auto gain = ControlLoopService::to_wire(
      {.model = Plant::Model::transfer_function(std::vector<float>{3}, std::vector<float>{2}),
       .effects = {.input_min = 0}});
  const proto::Signal unitless{"level", ""};
  v.push_back(h2d("set plant static gain", proto::Request::SetPlant,
                  proto::encode_set_plant(gain, {}, unitless), json_set_plant(gain, {}, unitless)));
  v.push_back(h2d("set disturbance", proto::Request::SetDisturbance,
                  proto::encode_set_disturbance(-0.75f), "{\"value\":-0.75}"));
  v.push_back(h2d("set running on", proto::Request::SetRunning, proto::encode_set_running(true),
                  "{\"running\":true}"));
  v.push_back(h2d("set running off", proto::Request::SetRunning, proto::encode_set_running(false),
                  "{\"running\":false}"));

  proto::State sim_state{.simulated = true,
                         .running = true,
                         .period = 0.001f,
                         .time = 12.5f,
                         .telemetry_module = 3,
                         .disturbance = 0.5f,
                         .controller = pid,
                         .reference = {.waveform = Waveform::Square,
                                       .offset = 0,
                                       .amplitude = 1,
                                       .period = 2,
                                       .delay = 0.1f},
                         .input = {"voltage", "V"},
                         .output = {"speed", "rad/s"},
                         .plant = motor};
  v.push_back(d2h("state simulated", proto::Reply::State, proto::encode_state(sim_state),
                  json_state(sim_state)));
  proto::State hw_state{.simulated = false,
                        .running = false,
                        .period = 0.002f,
                        .time = 0,
                        .telemetry_module = proto::kNoTelemetry,
                        .disturbance = 0,
                        .controller = adrc2,
                        .reference = {},
                        .input = {"current", "A"},
                        .output = {"position", "\xc2\xb0"},
                        .plant = {}};
  v.push_back(d2h("state hardware", proto::Reply::State, proto::encode_state(hw_state),
                  json_state(hw_state)));
  proto::State stopped = sim_state;
  stopped.running = false; // simulated but stopped: the two flag bits differ
  stopped.controller.type = ControllerType::AdrcFirstOrder;
  stopped.plant = first;
  v.push_back(d2h("state simulated stopped", proto::Reply::State, proto::encode_state(stopped),
                  json_state(stopped)));
  v.push_back(d2h("error invalid value", proto::Reply::Error,
                  proto::encode_error(0x11, proto::ErrorCode::InvalidValue, "invalid gains"),
                  "{\"request\":17,\"code\":2,\"message\":\"invalid gains\"}"));
  v.push_back(d2h("error not simulated", proto::Reply::Error,
                  proto::encode_error(0x13, proto::ErrorCode::NotSimulated, "real hardware"),
                  "{\"request\":19,\"code\":3,\"message\":\"real hardware\"}"));
  return v;
}

constexpr const char *kVectorsFile = "control_loop_vectors.txt";

} // namespace

TEST_CASE("every vector decodes back to what was encoded") {
  for (const auto &v : vectors()) {
    CAPTURE(v.name);
    switch (v.type) {
    case static_cast<uint8_t>(proto::Request::SetController):
      CHECK(proto::decode_set_controller(v.payload).has_value());
      break;
    case static_cast<uint8_t>(proto::Request::SetReference):
      CHECK(proto::decode_set_reference(v.payload).has_value());
      break;
    case static_cast<uint8_t>(proto::Request::SetPlant):
      CHECK(proto::decode_set_plant(v.payload).has_value());
      break;
    case static_cast<uint8_t>(proto::Reply::State): {
      const auto s = proto::decode_state(v.payload);
      REQUIRE(s.has_value());
      CHECK(proto::encode_state(*s) == v.payload);
      break;
    }
    default:
      break;
    }
  }
}

TEST_CASE("the vectors file is up to date") {
  espp::test::check_vectors_file(kVectorsFile, vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "Control Lab protocol (espp.control_loop v1) golden vectors.\n"
      "Generated by control_loop_host_test (\"generate the vectors file\"); edit the\n"
      "catalogue there, not this file. The web app's codec is checked against it by\n"
      "components/control_loop/web/test/control_lab_codec_test.js. Floats are\n"
      "printed to float precision; null is an unlimited (infinite) plant input limit.",
      vectors());
}
