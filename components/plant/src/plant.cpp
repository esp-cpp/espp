#include "plant.hpp"

#include <algorithm>
#include <cmath>

namespace espp {

namespace {

using Matrix = std::vector<double>; // square, row-major

Plant::Model invalid_model() {
  Plant::Model m;
  m.d = std::numeric_limits<float>::quiet_NaN();
  return m;
}

Plant::Model fail(std::string *error, const char *why) {
  if (error)
    *error = why;
  return invalid_model();
}

// C = A B for n x n matrices
Matrix multiply(const Matrix &a, const Matrix &b, size_t n) {
  Matrix c(n * n, 0.0);
  for (size_t i = 0; i < n; i++)
    for (size_t k = 0; k < n; k++) {
      const double aik = a[i * n + k];
      if (aik == 0.0)
        continue;
      for (size_t j = 0; j < n; j++)
        c[i * n + j] += aik * b[k * n + j];
    }
  return c;
}

// exp(M) for a square matrix, by scaling and squaring with a Taylor series:
// M / 2^s has a 1-norm <= 0.5, where 18 Taylor terms are accurate to double
// precision, then the result is squared s times.
Matrix expm(Matrix m, size_t n) {
  double norm = 0.0;
  for (size_t j = 0; j < n; j++) {
    double col = 0.0;
    for (size_t i = 0; i < n; i++)
      col += std::fabs(m[i * n + j]);
    norm = std::max(norm, col);
  }
  int squarings = 0;
  if (norm > 0.5)
    squarings = static_cast<int>(std::ceil(std::log2(norm / 0.5)));
  const double scale = std::ldexp(1.0, -squarings);
  std::transform(m.begin(), m.end(), m.begin(), [scale](double v) { return v * scale; });
  Matrix result(n * n, 0.0), term(n * n, 0.0);
  for (size_t i = 0; i < n; i++)
    result[i * n + i] = term[i * n + i] = 1.0;
  for (int k = 1; k <= 18; k++) {
    term = multiply(term, m, n);
    std::transform(term.begin(), term.end(), term.begin(), [k](double v) { return v / k; });
    for (size_t i = 0; i < n * n; i++)
      result[i] += term[i];
  }
  for (int i = 0; i < squarings; i++)
    result = multiply(result, result, n);
  return result;
}

// polynomial (highest power first) of prod(s - r) over the roots, real parts
std::vector<double> poly_from_roots(std::span<const std::complex<float>> roots) {
  std::vector<std::complex<double>> p{1.0};
  for (const auto &r : roots) {
    std::vector<std::complex<double>> next(p.size() + 1, 0.0);
    for (size_t i = 0; i < p.size(); i++) {
      next[i] += p[i];
      next[i + 1] -= p[i] * std::complex<double>(r);
    }
    p = std::move(next);
  }
  std::vector<double> out(p.size());
  for (size_t i = 0; i < p.size(); i++)
    out[i] = p[i].real();
  return out;
}

// whether every complex root has its conjugate in the list
bool conjugates_paired(std::span<const std::complex<float>> roots) {
  std::vector<bool> used(roots.size(), false);
  for (size_t i = 0; i < roots.size(); i++) {
    if (used[i] || roots[i].imag() == 0.0f)
      continue;
    const float tol = 1e-6f * std::max(1.0f, std::abs(roots[i]));
    bool found = false;
    for (size_t j = i + 1; j < roots.size() && !found; j++) {
      if (!used[j] && std::abs(roots[j] - std::conj(roots[i])) <= tol) {
        used[i] = used[j] = found = true;
      }
    }
    if (!found)
      return false;
  }
  return true;
}

Plant::Model tf_double(std::vector<double> num, std::vector<double> den, std::string *error) {
  auto strip = [](std::vector<double> &p) {
    size_t lead = 0;
    while (lead < p.size() && p[lead] == 0.0)
      lead++;
    p.erase(p.begin(), p.begin() + lead);
  };
  auto non_finite = [](double v) { return !std::isfinite(v); };
  if (std::any_of(num.begin(), num.end(), non_finite))
    return fail(error, "the numerator has a non-finite coefficient");
  if (std::any_of(den.begin(), den.end(), non_finite))
    return fail(error, "the denominator has a non-finite coefficient");
  strip(num);
  strip(den);
  if (den.empty())
    return fail(error, "the denominator is zero");
  if (num.size() > den.size())
    return fail(error, "the transfer function is improper (numerator order > denominator order)");
  const size_t n = den.size() - 1;
  if (n > Plant::kMaxOrder)
    return fail(error, "the model order is above Plant::kMaxOrder");
  // normalize to a monic denominator, pad the numerator to its length
  const double lead = den[0];
  std::transform(den.begin(), den.end(), den.begin(), [lead](double v) { return v / lead; });
  std::vector<double> b(den.size(), 0.0);
  for (size_t i = 0; i < num.size(); i++)
    b[den.size() - num.size() + i] = num[i] / lead;
  // controllable canonical form, as scipy.signal.tf2ss:
  //   A = [-a1 -a2 ... -an; I 0], B = [1 0 ... 0]', C = b[1:] - b0 a[1:], D = b0
  Plant::Model m;
  m.a.assign(n * n, 0.0f);
  m.b.assign(n, 0.0f);
  m.c.assign(n, 0.0f);
  for (size_t j = 0; j < n; j++) {
    m.a[j] = static_cast<float>(0.0 - den[j + 1]); // 0 - x: no -0 for a zero coefficient
    m.c[j] = static_cast<float>(b[j + 1] - b[0] * den[j + 1]);
  }
  for (size_t i = 1; i < n; i++)
    m.a[i * n + (i - 1)] = 1.0f;
  if (n > 0)
    m.b[0] = 1.0f;
  m.d = static_cast<float>(b[0]);
  if (!m.is_valid())
    return fail(error, "the model has a non-finite coefficient");
  if (error)
    error->clear();
  return m;
}

} // namespace

bool Plant::Model::is_valid() const {
  const size_t n = b.size();
  if (n > kMaxOrder || a.size() != n * n || c.size() != n || !std::isfinite(d))
    return false;
  auto finite = [](float v) { return std::isfinite(v); };
  return std::all_of(a.begin(), a.end(), finite) && std::all_of(b.begin(), b.end(), finite) &&
         std::all_of(c.begin(), c.end(), finite);
}

Plant::Model Plant::Model::transfer_function(std::span<const float> num, std::span<const float> den,
                                             std::string *error) {
  return tf_double(std::vector<double>(num.begin(), num.end()),
                   std::vector<double>(den.begin(), den.end()), error);
}

Plant::Model Plant::Model::zeros_poles_gain(std::span<const std::complex<float>> zeros,
                                            std::span<const std::complex<float>> poles, float gain,
                                            std::string *error) {
  if (!conjugates_paired(zeros))
    return fail(error, "a complex zero is missing its conjugate");
  if (!conjugates_paired(poles))
    return fail(error, "a complex pole is missing its conjugate");
  auto num = poly_from_roots(zeros);
  std::transform(num.begin(), num.end(), num.begin(), [gain](double v) { return v * gain; });
  return tf_double(std::move(num), poly_from_roots(poles), error);
}

Plant::Model Plant::Model::first_order(float gain, float time_constant) {
  return tf_double({gain}, {time_constant, 1.0}, nullptr);
}

Plant::Model Plant::Model::second_order(float gain, float natural_frequency, float damping_ratio) {
  const double wn = natural_frequency;
  return tf_double({gain * wn * wn}, {1.0, 2.0 * damping_ratio * wn, wn * wn}, nullptr);
}

Plant::Model Plant::Model::dc_motor(float inertia, float damping, float motor_constant,
                                    float resistance, float inductance, bool position) {
  const double J = inertia, b = damping, K = motor_constant, R = resistance, L = inductance;
  std::vector<double> den{J * L, J * R + b * L, b * R + K * K};
  if (position)
    den.push_back(0.0);
  return tf_double({K}, std::move(den), nullptr);
}

Plant::Model Plant::Model::mass_spring_damper(float mass, float damping, float stiffness) {
  return tf_double({1.0}, {mass, damping, stiffness}, nullptr);
}

Plant::Plant(const Config &config)
    : BaseComponent("Plant", config.log_level) {
  if (!set_config(config)) {
    Config fallback = config;
    fallback.model = Model{};
    set_config(fallback);
  }
}

bool Plant::Effects::is_valid() const {
  auto ok = [](float v) { return std::isfinite(v) && v >= 0.0f; };
  return !std::isnan(input_min) && !std::isnan(input_max) && input_min <= input_max &&
         ok(input_rate_limit) && ok(deadband) && ok(delay) && ok(noise) && ok(quantization);
}

bool Plant::set_config(const Config &config, bool reset_state) {
  if (!config.effects.is_valid()) {
    logger_.error("invalid effects (a negative or non-finite value, or input_min > input_max)");
    return false;
  }
  if (!config.model.is_valid()) {
    logger_.error("invalid model (order {}, a {}, c {}, d {})", config.model.order(),
                  config.model.a.size(), config.model.c.size(), config.model.d);
    return false;
  }
  std::lock_guard<std::mutex> lk(mutex_);
  const bool same_order = config.model.order() == x_.size();
  config_ = config;
  dt_ = -1.0f; // rediscretize on the next step
  if (reset_state || !same_order) {
    x_.assign(config_.model.order(), 0.0f);
    time_ = 0.0;
    rate_limited_ = applied_ = output_ = measurement_ = 0.0f;
    delay_line_.clear();
    rng_ = config_.effects.seed ? config_.effects.seed : 1;
    spare_valid_ = false;
  }
  return true;
}

Plant::Config Plant::get_config() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return config_;
}

void Plant::reset() {
  std::lock_guard<std::mutex> lk(mutex_);
  std::fill(x_.begin(), x_.end(), 0.0f);
  time_ = 0.0;
  rate_limited_ = applied_ = output_ = measurement_ = 0.0f;
  delay_line_.clear();
  rng_ = config_.effects.seed ? config_.effects.seed : 1;
  spare_valid_ = false;
}

void Plant::set_state(std::span<const float> values) {
  std::lock_guard<std::mutex> lk(mutex_);
  for (size_t i = 0; i < x_.size(); i++)
    x_[i] = i < values.size() ? values[i] : 0.0f;
  float y = config_.model.d * applied_;
  for (size_t i = 0; i < x_.size(); i++)
    y += config_.model.c[i] * x_[i];
  output_ = y;
}

bool Plant::update_discretization(float dt) {
  if (dt == dt_)
    return true;
  const auto &m = config_.model;
  const size_t n = m.order();
  // exp([A B; 0 0] dt) = [Ad Bd; 0 1]
  const size_t na = n + 1;
  Matrix aug(na * na, 0.0);
  for (size_t i = 0; i < n; i++) {
    for (size_t j = 0; j < n; j++)
      aug[i * na + j] = static_cast<double>(m.a[i * n + j]) * dt;
    aug[i * na + n] = static_cast<double>(m.b[i]) * dt;
  }
  const Matrix e = expm(std::move(aug), na);
  ad_.assign(n * n, 0.0f);
  bd_.assign(n, 0.0f);
  for (size_t i = 0; i < n; i++) {
    for (size_t j = 0; j < n; j++)
      ad_[i * n + j] = static_cast<float>(e[i * na + j]);
    bd_[i] = static_cast<float>(e[i * na + n]);
  }
  if (!std::all_of(ad_.begin(), ad_.end(), [](float v) { return std::isfinite(v); }))
    return false;
  dt_ = dt;
  return true;
}

float Plant::actuate(float input, float dt) {
  const auto &fx = config_.effects;
  float u = std::isfinite(input) ? input : 0.0f;
  u = std::clamp(u, fx.input_min, fx.input_max);
  if (fx.input_rate_limit > 0.0f) {
    const float max_change = fx.input_rate_limit * dt;
    u = std::clamp(u, rate_limited_ - max_change, rate_limited_ + max_change);
  }
  rate_limited_ = u;
  if (fx.deadband > 0.0f) {
    if (std::fabs(u) <= fx.deadband)
      u = 0.0f;
    else
      u -= std::copysign(fx.deadband, u);
  }
  return u;
}

float Plant::delayed(float input) {
  const float delay = config_.effects.delay;
  if (delay <= 0.0f)
    return input;
  // the input applied now reaches the model `delay` later; before then, the
  // model sees what was applied at time - delay (0 before the first input)
  delay_line_.push_back({time_, input});
  // 1 us of slack: float time steps add up to a time a few ulps off the delay
  const double due = time_ - delay + 1e-6;
  float value = 0.0f;
  // drop entries superseded by a newer one that is also due
  while (delay_line_.size() > 1 && delay_line_[1].time <= due)
    delay_line_.pop_front();
  if (delay_line_.front().time <= due)
    value = delay_line_.front().value;
  return value;
}

float Plant::gaussian() {
  if (spare_valid_) {
    spare_valid_ = false;
    return spare_;
  }
  auto uniform = [this]() {
    // xorshift32: small, fast, the same sequence on every platform
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return (static_cast<float>(rng_ >> 8) + 0.5f) * (1.0f / 16777216.0f); // (0, 1)
  };
  const float u1 = uniform(), u2 = uniform();
  const float r = std::sqrt(-2.0f * std::log(u1));
  constexpr float two_pi = 6.28318530718f;
  spare_ = r * std::sin(two_pi * u2);
  spare_valid_ = true;
  return r * std::cos(two_pi * u2);
}

float Plant::sense(float y) {
  const auto &fx = config_.effects;
  if (fx.noise > 0.0f)
    y += fx.noise * gaussian();
  if (fx.quantization > 0.0f)
    y = std::round(y / fx.quantization) * fx.quantization;
  return y;
}

float Plant::step(float input, float dt, float disturbance) {
  std::lock_guard<std::mutex> lk(mutex_);
  if (!(dt > 0.0f) || !std::isfinite(dt)) {
    measurement_ = sense(output_);
    return measurement_;
  }
  const float actuated = actuate(input, dt);
  applied_ = delayed(actuated);
  const float u = applied_ + (std::isfinite(disturbance) ? disturbance : 0.0f);
  const auto &m = config_.model;
  const size_t n = m.order();
  if (n > 0) {
    if (!update_discretization(dt)) {
      logger_.error("the model cannot be discretized for dt = {} s", dt);
      return measurement_;
    }
    next_.resize(n); // no allocation once sized: step() runs in control loops
    for (size_t i = 0; i < n; i++) {
      float v = bd_[i] * u;
      for (size_t j = 0; j < n; j++)
        v += ad_[i * n + j] * x_[j];
      next_[i] = v;
    }
    x_.swap(next_);
  }
  time_ += dt;
  float y = m.d * u;
  for (size_t i = 0; i < n; i++)
    y += m.c[i] * x_[i];
  output_ = y;
  measurement_ = sense(y);
  return measurement_;
}

float Plant::output() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return output_;
}

float Plant::measurement() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return measurement_;
}

float Plant::applied_input() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return applied_;
}

std::vector<float> Plant::state() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return x_;
}

float Plant::time() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return static_cast<float>(time_);
}

} // namespace espp
