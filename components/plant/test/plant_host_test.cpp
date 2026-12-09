// Host tests of espp::Plant: the model builders (against scipy.signal.tf2ss's
// realization), exact zero-order-hold stepping (against analytic step
// responses), the actuator and sensor effects, and the plant spec vectors
// shared with the web apps' JavaScript (plant_spec_vectors.txt; see the
// "plant spec vectors" cases at the end). From the repository root:
//
//   ./run_host_tests.sh plant

#include <cmath>
#include <complex>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "pid.hpp"
#include "plant.hpp"

using espp::Plant;
using Model = Plant::Model;

namespace {

Plant make(const Model &model, const Plant::Effects &effects = {}) {
  return Plant({.model = model, .effects = effects, .log_level = espp::Logger::Verbosity::NONE});
}

void check_model(const Model &m, const std::vector<float> &a, const std::vector<float> &b,
                 const std::vector<float> &c, float d) {
  REQUIRE(m.is_valid());
  REQUIRE(m.a.size() == a.size());
  REQUIRE(m.b.size() == b.size());
  REQUIRE(m.c.size() == c.size());
  for (size_t i = 0; i < a.size(); i++)
    CHECK(m.a[i] == doctest::Approx(a[i]).epsilon(1e-6));
  for (size_t i = 0; i < b.size(); i++)
    CHECK(m.b[i] == doctest::Approx(b[i]).epsilon(1e-6));
  for (size_t i = 0; i < c.size(); i++)
    CHECK(m.c[i] == doctest::Approx(c[i]).epsilon(1e-6));
  CHECK(m.d == doctest::Approx(d).epsilon(1e-6));
}

} // namespace

TEST_CASE("a transfer function gets scipy.signal.tf2ss's realization") {
  // scipy.signal.tf2ss([1, 3, 3], [1, 2, 1]):
  //   A = [[-2, -1], [1, 0]], B = [[1], [0]], C = [[1, 2]], D = [[1]]
  const float num[] = {1, 3, 3}, den[] = {1, 2, 1};
  check_model(Model::transfer_function(num, den), {-2, -1, 1, 0}, {1, 0}, {1, 2}, 1);
  // leading zeros are dropped and the denominator is made monic:
  // 2 / (4 s^2 + 8 s) -> A = [[-2, 0], [1, 0]], C = [[0, 0.5]]
  const float num2[] = {0, 0, 2}, den2[] = {0, 4, 8, 0};
  check_model(Model::transfer_function(num2, den2), {-2, 0, 1, 0}, {1, 0}, {0, 0.5f}, 0);
}

TEST_CASE("a static gain is a zero-order model") {
  const float num[] = {3}, den[] = {2};
  const Model m = Model::transfer_function(num, den);
  check_model(m, {}, {}, {}, 1.5f);
  Plant p = make(m);
  CHECK(p.step(2.0f, 0.01f) == doctest::Approx(3.0f));
}

TEST_CASE("an improper or empty transfer function has no model") {
  std::string error;
  const float num[] = {1, 0, 0}, den[] = {1, 1};
  CHECK_FALSE(Model::transfer_function(num, den, &error).is_valid());
  CHECK(error.find("improper") != std::string::npos);
  const float zero[] = {0, 0};
  CHECK_FALSE(Model::transfer_function(num, zero, &error).is_valid());
  CHECK(error.find("zero") != std::string::npos);
}

TEST_CASE("zeros, poles and gain expand to the transfer function") {
  using C = std::complex<float>;
  // 5 / ((s + 1 - 2j)(s + 1 + 2j)) = 5 / (s^2 + 2 s + 5)
  const C poles[] = {C(-1, 2), C(-1, -2)};
  check_model(Model::zeros_poles_gain({}, poles, 5.0f), {-2, -5, 1, 0}, {1, 0}, {0, 5}, 0);
  std::string error;
  const C unpaired[] = {C(-1, 2), C(-3, 0)};
  CHECK_FALSE(Model::zeros_poles_gain({}, unpaired, 1.0f, &error).is_valid());
  CHECK(error.find("conjugate") != std::string::npos);
}

TEST_CASE("a first-order step response is exact for any time step") {
  // y(t) = K (1 - exp(-t / tau))
  const float K = 2.0f, tau = 0.5f;
  for (const float dt : {0.001f, 0.01f, 0.1f, 0.25f}) {
    CAPTURE(dt);
    Plant p = make(Model::first_order(K, tau));
    const int steps = static_cast<int>(std::lround(1.0f / dt));
    for (int i = 0; i < steps; i++)
      p.step(1.0f, dt);
    CHECK(p.time() == doctest::Approx(1.0f).epsilon(1e-5));
    CHECK(p.output() == doctest::Approx(K * (1.0f - std::exp(-1.0f / tau))).epsilon(1e-5));
  }
}

TEST_CASE("an underdamped second-order step response matches the analytic one") {
  const float K = 1.5f, wn = 3.5f, zeta = 0.3f;
  Plant p = make(Model::second_order(K, wn, zeta));
  const float wd = wn * std::sqrt(1 - zeta * zeta);
  const float phi = std::acos(zeta);
  const float dt = 0.005f;
  for (int i = 1; i <= 600; i++) {
    p.step(1.0f, dt);
    if (i % 50 == 0) {
      const float t = i * dt;
      const float expected =
          K * (1 - std::exp(-zeta * wn * t) / std::sqrt(1 - zeta * zeta) * std::sin(wd * t + phi));
      CAPTURE(t);
      CHECK(p.output() == doctest::Approx(expected).epsilon(1e-4));
    }
  }
}

TEST_CASE("a stiff DC motor stays stable at a coarse time step") {
  // L / R = 0.1 ms electrical time constant, stepped at 10 ms
  const float J = 0.01f, b = 0.1f, K = 0.01f, R = 1.0f, L = 1e-4f;
  Plant p = make(Model::dc_motor(J, b, K, R, L));
  for (int i = 0; i < 500; i++)
    p.step(12.0f, 0.01f);
  // steady-state speed = K V / (b R + K^2)
  CHECK(p.output() == doctest::Approx(K * 12.0f / (b * R + K * K)).epsilon(1e-4));
  // the position output integrates it
  Plant pos = make(Model::dc_motor(J, b, K, R, L, /*position=*/true));
  for (int i = 0; i < 1000; i++)
    pos.step(12.0f, 0.01f);
  const float speed = K * 12.0f / (b * R + K * K);
  const float y1 = pos.output();
  pos.step(12.0f, 1.0f);
  CHECK(pos.output() - y1 == doctest::Approx(speed).epsilon(1e-3));
}

TEST_CASE("the mass-spring-damper settles at F / k") {
  Plant p = make(Model::mass_spring_damper(1.0f, 10.0f, 20.0f));
  for (int i = 0; i < 1000; i++)
    p.step(1.0f, 0.01f);
  CHECK(p.output() == doctest::Approx(1.0f / 20.0f).epsilon(1e-5));
}

TEST_CASE("input limits saturate the actuator") {
  Plant p = make(Model::first_order(1.0f, 0.1f), {.input_min = -1.0f, .input_max = 2.0f});
  for (int i = 0; i < 200; i++)
    p.step(100.0f, 0.01f);
  CHECK(p.applied_input() == doctest::Approx(2.0f));
  CHECK(p.output() == doctest::Approx(2.0f).epsilon(1e-4));
  p.step(-100.0f, 0.01f);
  CHECK(p.applied_input() == doctest::Approx(-1.0f));
}

TEST_CASE("the rate limit ramps the actuator") {
  Plant p = make(Model::first_order(1.0f, 0.1f), {.input_rate_limit = 10.0f});
  p.step(5.0f, 0.1f);
  CHECK(p.applied_input() == doctest::Approx(1.0f));
  p.step(5.0f, 0.1f);
  CHECK(p.applied_input() == doctest::Approx(2.0f));
  p.step(-5.0f, 0.1f);
  CHECK(p.applied_input() == doctest::Approx(1.0f));
}

TEST_CASE("the deadband is a dead zone") {
  Plant p = make(Model::first_order(1.0f, 0.1f), {.deadband = 0.5f});
  p.step(0.4f, 0.01f);
  CHECK(p.applied_input() == 0.0f);
  p.step(-0.4f, 0.01f);
  CHECK(p.applied_input() == 0.0f);
  p.step(1.5f, 0.01f);
  CHECK(p.applied_input() == doctest::Approx(1.0f));
  p.step(-1.5f, 0.01f);
  CHECK(p.applied_input() == doctest::Approx(-1.0f));
}

TEST_CASE("the transport delay holds the input back") {
  Plant p = make(Model::transfer_function(std::vector<float>{1.0f}, std::vector<float>{1.0f}),
                 {.delay = 0.05f});
  // a pure gain shows the delayed input directly
  std::vector<float> seen;
  for (int i = 0; i < 10; i++)
    seen.push_back(p.step(static_cast<float>(i + 1), 0.01f));
  // the input applied at time t (step i starts at t = i * 10 ms) is seen from t + 50 ms
  const std::vector<float> expected = {0, 0, 0, 0, 0, 1, 2, 3, 4, 5};
  for (size_t i = 0; i < seen.size(); i++) {
    CAPTURE(i);
    CHECK(seen[i] == doctest::Approx(expected[i]));
  }
}

TEST_CASE("measurement noise is seeded and has the configured spread") {
  const Model gain_one =
      Model::transfer_function(std::vector<float>{1.0f}, std::vector<float>{1.0f});
  Plant a = make(gain_one, {.noise = 0.2f, .seed = 7});
  Plant b = make(gain_one, {.noise = 0.2f, .seed = 7});
  double sum = 0, sum_sq = 0;
  const int n = 20000;
  for (int i = 0; i < n; i++) {
    const float ya = a.step(1.0f, 0.001f);
    REQUIRE(ya == b.step(1.0f, 0.001f));
    sum += ya - 1.0;
    sum_sq += (ya - 1.0) * (ya - 1.0);
  }
  CHECK(sum / n == doctest::Approx(0.0).epsilon(0.01).scale(1.0));
  CHECK(std::sqrt(sum_sq / n) == doctest::Approx(0.2).epsilon(0.03));
  CHECK(a.output() == 1.0f); // the true output has no noise
  a.reset();
  b.reset();
  CHECK(a.step(1.0f, 0.001f) == b.step(1.0f, 0.001f));
}

TEST_CASE("quantization rounds the measurement to its resolution") {
  Plant p = make(Model::transfer_function(std::vector<float>{1.0f}, std::vector<float>{1.0f}),
                 {.quantization = 0.25f});
  CHECK(p.step(0.3f, 0.01f) == doctest::Approx(0.25f));
  CHECK(p.step(0.4f, 0.01f) == doctest::Approx(0.5f));
  CHECK(p.output() == doctest::Approx(0.4f));
}

TEST_CASE("a disturbance enters after the actuator") {
  // an integrator: a constant disturbance ramps it even with the actuator saturated at 0
  Plant p = make(Model::transfer_function(std::vector<float>{1.0f}, std::vector<float>{1.0f, 0.0f}),
                 {.input_min = 0.0f, .input_max = 0.0f});
  for (int i = 0; i < 100; i++)
    p.step(5.0f, 0.01f, 2.0f);
  CHECK(p.applied_input() == 0.0f);
  CHECK(p.output() == doctest::Approx(2.0f).epsilon(1e-5));
}

TEST_CASE("set_config refuses an invalid model, set_state and reset") {
  Plant p = make(Model::first_order(1.0f, 1.0f));
  Model bad;
  bad.b = {1.0f};
  CHECK_FALSE(p.set_config({.model = bad}));
  CHECK(p.get_config().model.order() == 1);
  p.set_state(std::vector<float>{3.0f});
  CHECK(p.output() == doctest::Approx(3.0f));
  p.step(0.0f, 1.0f);
  CHECK(p.output() == doctest::Approx(3.0f * std::exp(-1.0f)).epsilon(1e-5));
  p.reset();
  CHECK(p.output() == 0.0f);
  CHECK(p.time() == 0.0f);
}

TEST_CASE("a PID loop on a simulated plant settles on the setpoint") {
  // the documented use: Pid::update(error, dt) against the plant, both stepped
  // by the same clock, no wall time involved
  Plant motor = make(Model::dc_motor(0.01f, 0.1f, 0.01f, 1.0f, 0.5f),
                     {.input_min = -12.0f, .input_max = 12.0f});
  espp::Pid pid({.kp = 100.0f,
                 .ki = 200.0f,
                 .kd = 1.0f,
                 .integrator_min = -12.0f,
                 .integrator_max = 12.0f,
                 .output_min = -12.0f,
                 .output_max = 12.0f,
                 .log_level = espp::Logger::Verbosity::NONE});
  const float setpoint = 1.0f, dt = 0.001f;
  float y = 0.0f;
  for (int i = 0; i < 5000; i++) {
    const float u = pid.update(setpoint - y, i == 0 ? 0.0f : dt);
    y = motor.step(u, dt);
  }
  CHECK(y == doctest::Approx(setpoint).epsilon(1e-3));
}

TEST_CASE("Pid::update(error, dt) integrates over the given time step") {
  espp::Pid pid({.kp = 0.0f,
                 .ki = 2.0f,
                 .kd = 0.0f,
                 .integrator_min = -100.0f,
                 .integrator_max = 100.0f,
                 .output_min = -100.0f,
                 .output_max = 100.0f,
                 .log_level = espp::Logger::Verbosity::NONE});
  float out = 0.0f;
  for (int i = 0; i < 10; i++)
    out = pid.update(1.0f, 0.1f);
  CHECK(out == doctest::Approx(2.0f));
  // derivative over dt
  espp::Pid d({.kp = 0.0f,
               .ki = 0.0f,
               .kd = 0.5f,
               .integrator_min = -100.0f,
               .integrator_max = 100.0f,
               .output_min = -100.0f,
               .output_max = 100.0f,
               .log_level = espp::Logger::Verbosity::NONE});
  d.update(0.0f, 0.0f);
  CHECK(d.update(1.0f, 0.1f) == doctest::Approx(5.0f));
}

// ---------------------------------------------------------------------------
// Plant spec vectors: the JSON plant specs (espp.plant/1) the web apps parse,
// each with the model and effects these builders give, in
// plant_spec_vectors.txt (name <TAB> spec <TAB> expected), which
// components/plant/web/test/plant_spec_test.js checks the JavaScript parser
// against. After a deliberate change, regenerate the file from this
// directory with
//
//   plant_host_test --no-skip -tc="generate the plant spec vectors file"

namespace {

struct SpecVector {
  SpecVector(std::string name, std::string spec, bool valid, Model model = {})
      : name(std::move(name))
      , spec(std::move(spec))
      , valid(valid)
      , model(std::move(model)) {
    if (!valid)
      this->model.d = std::numeric_limits<float>::quiet_NaN(); // no model
  }
  std::string name;
  std::string spec;
  bool valid;
  Model model;
  Plant::Effects effects{};
};

std::string num(float v) {
  if (std::isinf(v))
    return "null"; // JSON has no infinity: an unlimited input
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.9g", v);
  return buf;
}

std::string array(const std::vector<float> &v) {
  std::string out = "[";
  for (size_t i = 0; i < v.size(); i++)
    out += (i ? "," : "") + num(v[i]);
  return out + "]";
}

std::string expected_json(const SpecVector &v) {
  if (!v.valid)
    return "{\"error\":true}";
  const auto &m = v.model;
  const auto &e = v.effects;
  return "{\"model\":{\"a\":" + array(m.a) + ",\"b\":" + array(m.b) + ",\"c\":" + array(m.c) +
         ",\"d\":" + num(m.d) + "},\"effects\":{\"input_min\":" + num(e.input_min) +
         ",\"input_max\":" + num(e.input_max) + ",\"input_rate_limit\":" + num(e.input_rate_limit) +
         ",\"deadband\":" + num(e.deadband) + ",\"delay\":" + num(e.delay) +
         ",\"noise\":" + num(e.noise) + ",\"quantization\":" + num(e.quantization) +
         ",\"seed\":" + std::to_string(e.seed) + "}}";
}

std::vector<SpecVector> spec_vectors() {
  using C = std::complex<float>;
  auto tf = [](std::vector<float> n, std::vector<float> d) {
    return Model::transfer_function(n, d);
  };
  const std::string f = R"("format":"espp.plant/1")";
  std::vector<SpecVector> v;
  v.push_back({"tf", "{" + f + R"(,"model":{"type":"tf","num":[2],"den":[0.5,1]}})", true,
               tf({2}, {0.5f, 1})});
  v.push_back({"tf biproper", "{" + f + R"(,"model":{"type":"tf","num":[1,3,3],"den":[1,2,1]}})",
               true, tf({1, 3, 3}, {1, 2, 1})});
  v.push_back({"tf leading zeros",
               "{" + f + R"(,"model":{"type":"tf","num":[0,0,2],"den":[0,4,8,0]}})", true,
               tf({0, 0, 2}, {0, 4, 8, 0})});
  v.push_back({"tf static gain", "{" + f + R"(,"model":{"type":"tf","num":[3],"den":[2]}})", true,
               tf({3}, {2})});
  v.push_back({"tf third order",
               "{" + f + R"(,"model":{"type":"tf","num":[1,0.5],"den":[1,6,11,6]}})", true,
               tf({1, 0.5f}, {1, 6, 11, 6})});
  v.push_back(
      {"tf improper", "{" + f + R"(,"model":{"type":"tf","num":[1,0,0],"den":[1,1]}})", false});
  v.push_back(
      {"tf zero denominator", "{" + f + R"(,"model":{"type":"tf","num":[1],"den":[0,0]}})", false});
  {
    const C poles[] = {C(-1, 2), C(-1, -2)};
    v.push_back(
        {"zpk complex poles",
         "{" + f + R"(,"model":{"type":"zpk","zeros":[],"poles":[[-1,2],[-1,-2]],"gain":5}})", true,
         Model::zeros_poles_gain({}, poles, 5)});
  }
  {
    const C zeros[] = {C(-3, 0)};
    const C poles[] = {C(-1, 0), C(-2, 0), C(0, 0)};
    v.push_back({"zpk real",
                 "{" + f + R"(,"model":{"type":"zpk","zeros":[-3],"poles":[-1,-2,0],"gain":2}})",
                 true, Model::zeros_poles_gain(zeros, poles, 2)});
  }
  v.push_back({"zpk unpaired",
               "{" + f + R"(,"model":{"type":"zpk","zeros":[],"poles":[[-1,2],-3],"gain":1}})",
               false});
  {
    Model m;
    m.a = {0, 1, -4, -0.4f};
    m.b = {0, 1};
    m.c = {1, 0};
    m.d = 0;
    v.push_back(
        {"ss",
         "{" + f +
             R"(,"model":{"type":"ss","A":[[0,1],[-4,-0.4]],"B":[[0],[1]],"C":[[1,0]],"D":[[0]]}})",
         true, m});
  }
  {
    Model m;
    m.a = {-1};
    m.b = {2};
    m.c = {3};
    m.d = 0.5f;
    v.push_back({"ss flat vectors",
                 "{" + f + R"(,"model":{"type":"ss","A":[[-1]],"B":[2],"C":[3],"D":0.5}})", true,
                 m});
  }
  v.push_back(
      {"ss mismatched sizes",
       "{" + f + R"(,"model":{"type":"ss","A":[[0,1],[-4,-0.4]],"B":[[0]],"C":[[1,0]],"D":0}})",
       false});
  v.push_back({"ss two inputs",
               "{" + f + R"(,"model":{"type":"ss","A":[[-1]],"B":[[1,1]],"C":[[1]],"D":[[0,0]]}})",
               false});
  v.push_back({"first order",
               "{" + f + R"(,"model":{"type":"first_order","gain":2,"time_constant":0.5}})", true,
               Model::first_order(2, 0.5f)});
  v.push_back(
      {"second order",
       "{" + f +
           R"(,"model":{"type":"second_order","gain":1,"natural_frequency":3.5,"damping_ratio":0.45}})",
       true, Model::second_order(1, 3.5f, 0.45f)});
  v.push_back(
      {"dc motor speed",
       "{" + f +
           R"(,"model":{"type":"dc_motor","inertia":0.01,"damping":0.1,"motor_constant":0.01,"resistance":1,"inductance":0.5}})",
       true, Model::dc_motor(0.01f, 0.1f, 0.01f, 1, 0.5f)});
  v.push_back(
      {"dc motor position",
       "{" + f +
           R"(,"model":{"type":"dc_motor","inertia":0.01,"damping":0.1,"motor_constant":0.01,"resistance":1,"inductance":0.5,"output":"position"}})",
       true, Model::dc_motor(0.01f, 0.1f, 0.01f, 1, 0.5f, true)});
  v.push_back(
      {"mass spring damper",
       "{" + f + R"(,"model":{"type":"mass_spring_damper","mass":1,"damping":10,"stiffness":20}})",
       true, Model::mass_spring_damper(1, 10, 20)});
  {
    SpecVector e{
        "effects",
        "{" + f +
            R"(,"name":"Heater","input":{"name":"power","unit":"W"},"output":{"name":"temperature","unit":"C"},)"
            R"("model":{"type":"first_order","gain":0.5,"time_constant":30},)"
            R"("effects":{"input_limits":[0,100],"input_rate_limit":50,"deadband":0.5,"delay":2,"noise":0.05,"quantization":0.0625,"seed":42}})",
        true, Model::first_order(0.5f, 30)};
    e.effects = {.input_min = 0,
                 .input_max = 100,
                 .input_rate_limit = 50,
                 .deadband = 0.5f,
                 .delay = 2,
                 .noise = 0.05f,
                 .quantization = 0.0625f,
                 .seed = 42};
    v.push_back(e);
  }
  {
    SpecVector e{
        "one-sided limit",
        "{" + f +
            R"(,"model":{"type":"tf","num":[1],"den":[1,1]},"effects":{"input_limits":[null,5]}})",
        true, tf({1}, {1, 1})};
    e.effects.input_max = 5;
    v.push_back(e);
  }
  v.push_back({"negative delay",
               "{" + f + R"(,"model":{"type":"tf","num":[1],"den":[1,1]},"effects":{"delay":-1}})",
               false});
  v.push_back({"unknown type", "{" + f + R"(,"model":{"type":"bode","data":[]}})", false});
  v.push_back({"unknown format",
               R"({"format":"espp.plant/2","model":{"type":"tf","num":[1],"den":[1,1]}})", false});
  v.push_back({"no model", "{" + f + "}", false});
  return v;
}

std::string vector_line(const SpecVector &v) {
  return v.name + "\t" + v.spec + "\t" + expected_json(v);
}

constexpr const char *kVectorsFile = "plant_spec_vectors.txt";

} // namespace

TEST_CASE("plant spec vectors: every valid one builds a valid model") {
  for (const auto &v : spec_vectors()) {
    CAPTURE(v.name);
    CHECK(v.model.is_valid() == v.valid);
  }
}

TEST_CASE("plant spec vectors: the committed file is up to date") {
  std::ifstream in(kVectorsFile);
  REQUIRE_MESSAGE(in.good(), "no ", kVectorsFile,
                  " in the working directory (ctest runs the test from its source directory)");
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);)
    if (!line.empty() && line[0] != '#')
      lines.push_back(line);
  const auto vectors = spec_vectors();
  REQUIRE_MESSAGE(lines.size() == vectors.size(), kVectorsFile,
                  " is stale: regenerate it (\"generate the plant spec vectors file\")");
  for (size_t i = 0; i < vectors.size(); i++) {
    CAPTURE(vectors[i].name);
    CHECK(lines[i] == vector_line(vectors[i]));
  }
}

TEST_CASE("generate the plant spec vectors file" * doctest::skip()) {
  std::ofstream out(kVectorsFile);
  REQUIRE(out.good());
  out << "# Generated by plant_host_test (\"generate the plant spec vectors file\"); edit the\n"
         "# catalogue there, not this file. Each line: name <TAB> plant spec (JSON) <TAB> the\n"
         "# model and effects espp::Plant builds from it, or {\"error\":true} when the spec\n"
         "# must be refused (JSON; null = an unlimited input). The web apps' parser\n"
         "# (components/plant/web/plant_spec.js) is checked against it by\n"
         "# components/plant/web/test/plant_spec_test.js.\n";
  for (const auto &v : spec_vectors())
    out << vector_line(v) << "\n";
}
