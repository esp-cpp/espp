#include "switch_pro_host.hpp"

#include <algorithm>
#include <cstring>
#include <string_view>

#include "format.hpp"
#include "hid-rp-rumble.hpp"

using namespace espp;

namespace {
using Stage = SwitchProHost::Stage;

constexpr uint8_t kInitReport = 0x80;       // host -> controller: init commands
constexpr uint8_t kInitReplyReport = 0x81;  // controller -> host: their replies
constexpr uint8_t kSubcommandReport = 0x01; // host -> controller: rumble + subcommand
constexpr uint8_t kRumbleReport = 0x10;     // host -> controller: rumble only
constexpr uint8_t kReplyReport = 0x21;      // controller -> host: input + subcommand reply
constexpr uint8_t kInputReport = 0x30;      // controller -> host: full input

constexpr uint32_t kFactoryStickCalibration = 0x603D; // left 9 bytes, right 9 bytes
constexpr uint32_t kUserStickCalibration = 0x8010;    // magic B2 A1 + left 9, magic + right 9

const char *stage_name(Stage s) {
  switch (s) {
  case Stage::Idle:
    return "idle";
  case Stage::DeviceInfo:
    return "device info";
  case Stage::Handshake:
  case Stage::Handshake2:
    return "handshake";
  case Stage::BaudRate:
    return "baud rate";
  case Stage::UsbOnly:
    return "USB only";
  case Stage::InputMode:
    return "input mode";
  case Stage::FactoryCalibration:
    return "factory calibration";
  case Stage::UserCalibration:
    return "user calibration";
  case Stage::Vibration:
    return "vibration";
  case Stage::PlayerLights:
    return "player lights";
  case Stage::Running:
    return "running";
  }
  return "?";
}

Stage stage_after(Stage s) {
  switch (s) {
  case Stage::DeviceInfo:
    return Stage::Handshake;
  case Stage::Handshake:
    return Stage::BaudRate;
  case Stage::BaudRate:
    return Stage::Handshake2;
  case Stage::Handshake2:
    return Stage::UsbOnly;
  case Stage::UsbOnly:
    return Stage::InputMode;
  case Stage::InputMode:
    return Stage::FactoryCalibration;
  case Stage::FactoryCalibration:
    return Stage::UserCalibration;
  case Stage::UserCalibration:
    return Stage::Vibration;
  case Stage::Vibration:
    return Stage::PlayerLights;
  default:
    return Stage::Running;
  }
}

// Whether a calibration describes a real stick: its center near the middle
// and its travel well inside the 12-bit range. Some third-party controllers
// that present themselves as a Pro controller store the whole range (center
// 2048, travel 2047 / 2048), which would keep their sticks from ever reaching
// full deflection; they get the typical values instead.
bool plausible(const SwitchProHost::StickCalibration &c) {
  auto ok = [](const SwitchProHost::StickCalibration::Axis &a) {
    return a.center >= 1000 && a.center <= 3100 && a.above >= 500 && a.above <= 1900 &&
           a.below >= 500 && a.below <= 1900;
  };
  return ok(c.x) && ok(c.y);
}

bool same_state(const GamepadState &a, const GamepadState &b) {
  return a.buttons == b.buttons && a.axes == b.axes;
}

} // namespace

int32_t SwitchProHost::normalize_axis(uint16_t raw, const StickCalibration::Axis &axis) {
  const int32_t v = static_cast<int32_t>(raw) - axis.center;
  const int32_t range = v >= 0 ? axis.above : axis.below;
  if (range <= 0)
    return 0;
  // a reading past the calibrated travel (a worn stick, a calibration that
  // does not quite reach the edge) is full deflection, not more
  return std::clamp<int32_t>(v * GamepadState::AXIS_MAX / range, -GamepadState::AXIS_MAX,
                             GamepadState::AXIS_MAX);
}

SwitchProHost::SwitchProHost(const Config &config)
    : BaseComponent("SwitchProHost", config.log_level)
    , config_(config) {}

void SwitchProHost::start() {
  std::lock_guard<std::mutex> lk(mutex_);
  have_state_ = false;
  left_cal_ = right_cal_ = StickCalibration{};
  left_cal_source_ = right_cal_source_ = "typical";
  ready_pending_ = false;
  begin_stage(Stage::DeviceInfo);
}

SwitchProHost::Stage SwitchProHost::stage() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return stage_;
}

GamepadState SwitchProHost::state() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return state_;
}

std::pair<SwitchProHost::StickCalibration, SwitchProHost::StickCalibration>
SwitchProHost::calibration() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return {left_cal_, right_cal_};
}

void SwitchProHost::begin_stage(Stage stage) {
  logger_.debug("-> {}", stage_name(stage));
  stage_ = stage;
  tries_ = 0;
  if (stage == Stage::Running) {
    finish();
    return;
  }
  send_stage_packet();
}

void SwitchProHost::next_stage(Stage after) { begin_stage(stage_after(after)); }

void SwitchProHost::finish() {
  stage_ = Stage::Running;
  ready_pending_ = true;
  logger_.info("running: stick calibration {} / {}, centers L ({}, {}) R ({}, {})",
               left_cal_source_, right_cal_source_, left_cal_.x.center, left_cal_.y.center,
               right_cal_.x.center, right_cal_.y.center);
}

void SwitchProHost::send_stage_packet() {
  tries_++;
  sent_at_ = clock::now();
  switch (stage_) {
  case Stage::DeviceInfo:
    send_init(0x01);
    break;
  case Stage::Handshake:
  case Stage::Handshake2:
    send_init(0x02);
    break;
  case Stage::BaudRate:
    send_init(0x03);
    break;
  case Stage::UsbOnly:
    send_init(0x04);
    break;
  case Stage::InputMode: {
    const uint8_t args[] = {kInputReport}; // the full input report
    send_subcommand(0x03, args);
    break;
  }
  case Stage::FactoryCalibration:
    send_spi_read(kFactoryStickCalibration, 18);
    break;
  case Stage::UserCalibration:
    send_spi_read(kUserStickCalibration, 22);
    break;
  case Stage::Vibration: {
    const uint8_t args[] = {0x01};
    send_subcommand(0x48, args);
    break;
  }
  case Stage::PlayerLights: {
    const uint8_t args[] = {player_bits(config_.player)};
    send_subcommand(0x30, args);
    break;
  }
  default:
    break;
  }
}

bool SwitchProHost::send_init(uint8_t command) {
  if (!config_.send_report)
    return false;
  std::array<uint8_t, output_report_size> payload{};
  payload[0] = command;
  return config_.send_report(kInitReport, payload);
}

bool SwitchProHost::send_subcommand(uint8_t id, std::span<const uint8_t> args) {
  if (!config_.send_report)
    return false;
  // [packet number][rumble (8)][subcommand][arguments...]
  std::array<uint8_t, output_report_size> payload{};
  payload[0] = counter_;
  counter_ = static_cast<uint8_t>((counter_ + 1) & 0x0F);
  std::memcpy(&payload[1], rumble_.data(), rumble_.size());
  payload[9] = id;
  const size_t n = std::min(args.size(), payload.size() - 10);
  std::memcpy(&payload[10], args.data(), n);
  return config_.send_report(kSubcommandReport, payload);
}

bool SwitchProHost::send_spi_read(uint32_t address, uint8_t length) {
  const uint8_t args[] = {
      static_cast<uint8_t>(address & 0xFF), static_cast<uint8_t>((address >> 8) & 0xFF),
      static_cast<uint8_t>((address >> 16) & 0xFF), static_cast<uint8_t>(address >> 24), length};
  return send_subcommand(0x10, args);
}

uint8_t SwitchProHost::player_bits(int player) {
  return player >= 1 && player <= 4 ? static_cast<uint8_t>(1u << (player - 1)) : 0;
}

void SwitchProHost::update() {
  bool ready = false;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (stage_ != Stage::Idle && stage_ != Stage::Running) {
      // (USB only may have no reply: after its timeout it simply moves on)
      if (clock::now() - sent_at_ >= config_.reply_timeout) {
        if (stage_ == Stage::UsbOnly) {
          next_stage(Stage::UsbOnly);
        } else if (tries_ < config_.max_tries) {
          send_stage_packet();
        } else {
          logger_.warn("no reply to '{}' after {} tries: skipping it", stage_name(stage_), tries_);
          next_stage(stage_);
        }
      }
    }
    ready = std::exchange(ready_pending_, false);
  }
  // (finish() sets ready_pending_ under the lock, which cppcheck does not follow)
  // cppcheck-suppress knownConditionTrueFalse
  if (ready && config_.on_ready)
    config_.on_ready();
}

void SwitchProHost::on_input_report(std::span<const uint8_t> report) {
  if (report.empty())
    return;
  const uint8_t id = report[0];
  std::optional<GamepadState> decoded;
  bool publish = false;
  bool ready = false;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (id == kInitReplyReport || id == kReplyReport)
      handle_reply(report);
    if (id == kInputReport || id == kReplyReport) {
      decoded = decode_input(report, left_cal_, right_cal_);
      if (decoded) {
        publish = !config_.only_on_change || !have_state_ || !same_state(*decoded, state_);
        state_ = *decoded;
        have_state_ = true;
      }
    }
    ready = std::exchange(ready_pending_, false);
  }
  if (ready && config_.on_ready)
    config_.on_ready();
  if (publish && config_.on_state)
    config_.on_state(*decoded);
}

void SwitchProHost::handle_reply(std::span<const uint8_t> report) {
  if (report[0] == kInitReplyReport) {
    if (report.size() < 2)
      return;
    const uint8_t command = report[1];
    const bool matches =
        (stage_ == Stage::DeviceInfo && command == 0x01) ||
        ((stage_ == Stage::Handshake || stage_ == Stage::Handshake2) && command == 0x02) ||
        (stage_ == Stage::BaudRate && command == 0x03) ||
        (stage_ == Stage::UsbOnly && command == 0x04);
    if (matches)
      next_stage(stage_);
    return;
  }
  // 0x21: [id][timer][battery][buttons (3)][sticks (6)][vibrator][ack][subcommand][data...]
  if (report.size() < 15)
    return;
  const uint8_t subcommand = report[14];
  const auto data = report.subspan(15);
  switch (stage_) {
  case Stage::InputMode:
    if (subcommand == 0x03)
      next_stage(stage_);
    break;
  case Stage::FactoryCalibration:
  case Stage::UserCalibration: {
    // SPI read reply: [address (4, LE)][length][bytes...]
    if (subcommand != 0x10 || data.size() < 5)
      break;
    const uint32_t address =
        data[0] | (data[1] << 8) | (data[2] << 16) | (static_cast<uint32_t>(data[3]) << 24);
    const auto bytes = data.subspan(5);
    {
      // the bytes as hex, by hand: fmt's range formatter trips MSVC's
      // unreachable-code warning (C4702) in fmt/ranges.h
      static constexpr char kDigits[] = "0123456789abcdef";
      char hex[3 * 32 + 1] = {};
      size_t n = 0;
      for (uint8_t b : bytes.first(std::min<size_t>({bytes.size(), data[4], 32}))) {
        hex[n++] = kDigits[b >> 4];
        hex[n++] = kDigits[b & 0x0F];
        hex[n++] = ' ';
      }
      logger_.debug("SPI {:#06x} ({} bytes, ack {:#04x}): {}", address, data[4], report[13],
                    std::string_view(hex, n));
    }
    if (stage_ == Stage::FactoryCalibration && address == kFactoryStickCalibration &&
        bytes.size() >= 18) {
      if (auto l = parse_calibration(bytes.subspan<0, 9>(), true); l && plausible(*l)) {
        left_cal_ = *l;
        left_cal_source_ = "factory";
      }
      if (auto r = parse_calibration(bytes.subspan<9, 9>(), false); r && plausible(*r)) {
        right_cal_ = *r;
        right_cal_source_ = "factory";
      }
      next_stage(stage_);
    } else if (stage_ == Stage::UserCalibration && address == kUserStickCalibration &&
               bytes.size() >= 22) {
      // each stick's user calibration is there only after its magic B2 A1
      if (bytes[0] == 0xB2 && bytes[1] == 0xA1) {
        if (auto l = parse_calibration(bytes.subspan<2, 9>(), true); l && plausible(*l)) {
          left_cal_ = *l;
          left_cal_source_ = "user";
        }
      }
      if (bytes[11] == 0xB2 && bytes[12] == 0xA1) {
        if (auto r = parse_calibration(bytes.subspan<13, 9>(), false); r && plausible(*r)) {
          right_cal_ = *r;
          right_cal_source_ = "user";
        }
      }
      next_stage(stage_);
    }
    break;
  }
  case Stage::Vibration:
    if (subcommand == 0x48)
      next_stage(stage_);
    break;
  case Stage::PlayerLights:
    if (subcommand == 0x30)
      next_stage(stage_);
    break;
  default:
    break;
  }
}

bool SwitchProHost::set_rumble(const RumbleState &rumble) {
  using M = RumbleState::Motor;
  std::lock_guard<std::mutex> lk(mutex_);
  rumble_ = hid_rp::encode_switch_rumble({rumble.level(M::Strong), rumble.level(M::Weak)});
  if (!config_.send_report || stage_ != Stage::Running)
    return false;
  // [packet number][rumble (8)]
  std::array<uint8_t, output_report_size> payload{};
  payload[0] = counter_;
  counter_ = static_cast<uint8_t>((counter_ + 1) & 0x0F);
  std::memcpy(&payload[1], rumble_.data(), rumble_.size());
  return config_.send_report(kRumbleReport, payload);
}

bool SwitchProHost::set_player(int player) {
  std::lock_guard<std::mutex> lk(mutex_);
  config_.player = player;
  if (stage_ != Stage::Running)
    return stage_ != Stage::Idle; // it is set as part of the handshake
  const uint8_t args[] = {player_bits(player)};
  return send_subcommand(0x30, args);
}

std::optional<SwitchProHost::StickCalibration>
SwitchProHost::parse_calibration(std::span<const uint8_t, 9> d, bool left) {
  if (std::all_of(d.begin(), d.end(), [](uint8_t b) { return b == 0xFF; }))
    return std::nullopt; // not programmed
  // three 12-bit (x, y) pairs
  auto pair_at = [&](size_t i) {
    const uint16_t x = static_cast<uint16_t>(d[i] | ((d[i + 1] & 0x0F) << 8));
    const uint16_t y = static_cast<uint16_t>((d[i + 1] >> 4) | (d[i + 2] << 4));
    return std::pair<uint16_t, uint16_t>{x, y};
  };
  // left: above, center, below; right: center, below, above
  const auto above = left ? pair_at(0) : pair_at(6);
  const auto center = left ? pair_at(3) : pair_at(0);
  const auto below = left ? pair_at(6) : pair_at(3);
  StickCalibration c;
  c.x = {center.first, above.first, below.first};
  c.y = {center.second, above.second, below.second};
  if (c.x.above == 0 || c.x.below == 0 || c.y.above == 0 || c.y.below == 0)
    return std::nullopt;
  return c;
}

std::optional<GamepadState> SwitchProHost::decode_input(std::span<const uint8_t> report,
                                                        const StickCalibration &left,
                                                        const StickCalibration &right) {
  // [id][timer][battery][right buttons][shared buttons][left buttons][L stick (3)][R stick (3)]
  if (report.size() < 12 || (report[0] != kInputReport && report[0] != kReplyReport))
    return std::nullopt;
  using B = GamepadState::Button;
  using A = GamepadState::Axis;
  const uint8_t r = report[3];
  const uint8_t s = report[4];
  const uint8_t l = report[5];
  GamepadState g;
  // Nintendo's labels, by position: B south, A east, Y west, X north
  g.set(B::West, r & 0x01);   // Y
  g.set(B::North, r & 0x02);  // X
  g.set(B::South, r & 0x04);  // B
  g.set(B::East, r & 0x08);   // A
  g.set(B::R1, r & 0x40);     // R
  g.set(B::R2, r & 0x80);     // ZR
  g.set(B::Select, s & 0x01); // -
  g.set(B::Start, s & 0x02);  // +
  g.set(B::R3, s & 0x04);
  g.set(B::L3, s & 0x08);
  g.set(B::Home, s & 0x10);
  g.set(B::Capture, s & 0x20);
  g.set(B::Down, l & 0x01);
  g.set(B::Up, l & 0x02);
  g.set(B::Right, l & 0x04);
  g.set(B::Left, l & 0x08);
  g.set(B::L1, l & 0x40); // L
  g.set(B::L2, l & 0x80); // ZL
  // the triggers are digital
  g.set(A::LeftTrigger, (l & 0x80) ? GamepadState::AXIS_MAX : 0);
  g.set(A::RightTrigger, (r & 0x80) ? GamepadState::AXIS_MAX : 0);
  const uint16_t lx = static_cast<uint16_t>(report[6] | ((report[7] & 0x0F) << 8));
  const uint16_t ly = static_cast<uint16_t>((report[7] >> 4) | (report[8] << 4));
  const uint16_t rx = static_cast<uint16_t>(report[9] | ((report[10] & 0x0F) << 8));
  const uint16_t ry = static_cast<uint16_t>((report[10] >> 4) | (report[11] << 4));
  g.set(A::LeftX, normalize_axis(lx, left.x));
  g.set(A::LeftY, -normalize_axis(ly, left.y)); // up positive on the wire, down in GamepadState
  g.set(A::RightX, normalize_axis(rx, right.x));
  g.set(A::RightY, -normalize_axis(ry, right.y));
  return g;
}
