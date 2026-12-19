// espp::HostGamepad: one backend per platform (see host_gamepad.hpp).

#include "host_gamepad.hpp"

#include <algorithm>
#include <cctype>
#include <string>

#if defined(__linux__)
#include <array>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "gamepad_state_evdev.hpp"
#elif defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// windows.h first
#include <mmsystem.h>

#include "gamepad_state_xinput.hpp"
#endif

namespace espp {

namespace {
std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

/// Whether a device answers to a Config::device: its id, or part of its name.
bool matches(const HostGamepad::DeviceInfo &d, const std::string &wanted) {
  if (wanted.empty() || d.id == wanted) {
    return true;
  }
  return lower(d.name).find(lower(wanted)) != std::string::npos;
}
} // namespace

/// One open controller.
class HostGamepad::Backend {
public:
  virtual ~Backend() = default;
  /// Read what is waiting into state; false if the device is gone.
  virtual bool read(GamepadState &state, bool &changed) = 0;
};

#if defined(__linux__)

namespace {
constexpr size_t bits_to_longs(size_t bits) {
  return (bits + 8 * sizeof(unsigned long) - 1) / (8 * sizeof(unsigned long));
}
template <size_t BITS> bool test_bit(const std::array<unsigned long, bits_to_longs(BITS)> &a,
                                     size_t bit) {
  return bit < BITS && (a[bit / (8 * sizeof(unsigned long))] >> (bit % (8 * sizeof(unsigned long)))) & 1ul;
}

struct EvdevCaps {
  std::array<unsigned long, bits_to_longs(KEY_CNT)> keys{};
  std::array<unsigned long, bits_to_longs(ABS_CNT)> abs{};
  std::string name;
  bool gamepad{false};
  bool joystick{false};
};

/// What an evdev device can report; nullopt for anything that is not a pad or a stick.
std::optional<EvdevCaps> probe(int fd) {
  EvdevCaps caps;
  if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(caps.keys)), caps.keys.data()) < 0 ||
      ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(caps.abs)), caps.abs.data()) < 0) {
    return std::nullopt;
  }
  caps.gamepad = test_bit<KEY_CNT>(caps.keys, BTN_GAMEPAD);
  caps.joystick = test_bit<KEY_CNT>(caps.keys, BTN_JOYSTICK);
  const bool stick = test_bit<ABS_CNT>(caps.abs, ABS_X) && test_bit<ABS_CNT>(caps.abs, ABS_Y);
  if (!stick || !(caps.gamepad || caps.joystick)) {
    return std::nullopt;
  }
  char name[256] = {};
  if (ioctl(fd, EVIOCGNAME(sizeof(name) - 1), name) < 0) {
    std::strcpy(name, "unknown");
  }
  caps.name = name;
  return caps;
}

std::vector<std::string> event_nodes() {
  std::vector<std::string> nodes;
  std::error_code ec;
  for (const auto &entry : std::filesystem::directory_iterator("/dev/input", ec)) {
    const std::string fname = entry.path().filename().string();
    if (fname.rfind("event", 0) == 0) {
      nodes.push_back(entry.path().string());
    }
  }
  // event2 before event10
  std::sort(nodes.begin(), nodes.end(), [](const std::string &a, const std::string &b) {
    return a.size() != b.size() ? a.size() < b.size() : a < b;
  });
  return nodes;
}

class EvdevBackend : public HostGamepad::Backend {
public:
  EvdevBackend(int fd, const EvdevCaps &caps)
      : fd_(fd) {
    std::array<bool, EvdevGamepadDecoder::Abs::COUNT> has{};
    for (size_t code = 0; code < has.size(); code++) {
      has[code] = test_bit<ABS_CNT>(caps.abs, code);
    }
    decoder_ = rebuilt(EvdevGamepadDecoder::detect_layout(has, caps.gamepad), has);
    resync();
  }

  ~EvdevBackend() override { ::close(fd_); }

  bool read(GamepadState &state, bool &changed) override {
    input_event events[64];
    while (true) {
      const ssize_t n = ::read(fd_, events, sizeof(events));
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          break;
        }
        if (errno == EINTR) {
          continue;
        }
        return false; // ENODEV: unplugged
      }
      if (n == 0) {
        break;
      }
      const size_t count = static_cast<size_t>(n) / sizeof(input_event);
      for (size_t i = 0; i < count; i++) {
        const input_event &e = events[i];
        if (e.type == EV_SYN && e.code == SYN_DROPPED) {
          dropped_ = true; // ignore until the next SYN_REPORT, then re-read
          continue;
        }
        if (dropped_) {
          if (e.type == EV_SYN && e.code == SYN_REPORT) {
            dropped_ = false;
            resync();
            changed = changed || decoder_.state() != state;
            state = decoder_.state();
          }
          continue;
        }
        if (decoder_.handle(e.type, e.code, e.value)) {
          changed = changed || decoder_.state() != state;
          state = decoder_.state();
        }
      }
    }
    return true;
  }

private:
  /// A decoder for the layout, with the ranges already set.
  EvdevGamepadDecoder rebuilt(EvdevGamepadDecoder::Layout layout,
                              const std::array<bool, EvdevGamepadDecoder::Abs::COUNT> &has) {
    EvdevGamepadDecoder d(layout);
    for (size_t code = 0; code < has.size(); code++) {
      input_absinfo info{};
      if (has[code] && ioctl(fd_, EVIOCGABS(code), &info) == 0) {
        d.set_axis_range(static_cast<uint16_t>(code), info.minimum, info.maximum);
      }
    }
    return d;
  }

  /// The device's whole state now: after opening and after SYN_DROPPED.
  void resync() {
    std::array<unsigned long, bits_to_longs(KEY_CNT)> keys{};
    if (ioctl(fd_, EVIOCGKEY(sizeof(keys)), keys.data()) >= 0) {
      for (uint16_t code = BTN_JOYSTICK; code < BTN_TRIGGER_HAPPY1 + 4; code++) {
        decoder_.handle(EV_KEY, code, test_bit<KEY_CNT>(keys, code) ? 1 : 0);
      }
    }
    for (uint16_t code = 0; code < EvdevGamepadDecoder::Abs::COUNT; code++) {
      input_absinfo info{};
      if (ioctl(fd_, EVIOCGABS(code), &info) == 0) {
        decoder_.handle(EV_ABS, code, info.value);
      }
    }
    decoder_.handle(EV_SYN, SYN_REPORT, 0);
  }

  int fd_;
  EvdevGamepadDecoder decoder_;
  bool dropped_{false};
};
} // namespace

static std::vector<HostGamepad::DeviceInfo> list_devices() {
  std::vector<HostGamepad::DeviceInfo> out;
  for (const auto &node : event_nodes()) {
    const int fd = ::open(node.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      continue; // no permission (not in the input group), or gone
    }
    if (auto caps = probe(fd)) {
      out.push_back({"evdev:" + node, caps->name, caps->gamepad});
    }
    ::close(fd);
  }
  return out;
}

static std::unique_ptr<HostGamepad::Backend> open_device(const HostGamepad::DeviceInfo &d) {
  const std::string node = d.id.substr(std::string("evdev:").size());
  const int fd = ::open(node.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    return nullptr;
  }
  auto caps = probe(fd);
  if (!caps) {
    ::close(fd);
    return nullptr;
  }
  return std::make_unique<EvdevBackend>(fd, *caps);
}

#elif defined(_WIN32)

namespace {
// XInput, loaded at run time: xinput1_4.dll (Windows 8+), else xinput9_1_0.dll.
// Ordinal 100 is XInputGetStateEx, which also reports the Guide button.
struct XInputStateRaw {
  DWORD packet;
  WORD buttons;
  BYTE left_trigger;
  BYTE right_trigger;
  SHORT lx, ly, rx, ry;
  DWORD reserved; // XInputGetStateEx (ordinal 100) writes past XINPUT_STATE
};
using XInputGetStateFn = DWORD(WINAPI *)(DWORD, XInputStateRaw *);

XInputGetStateFn xinput_get_state() {
  static XInputGetStateFn fn = []() -> XInputGetStateFn {
    for (const char *dll : {"xinput1_4.dll", "xinput1_3.dll", "xinput9_1_0.dll"}) {
      if (HMODULE m = LoadLibraryA(dll)) {
        if (auto ex = GetProcAddress(m, reinterpret_cast<LPCSTR>(100))) {
          return reinterpret_cast<XInputGetStateFn>(ex);
        }
        if (auto plain = GetProcAddress(m, "XInputGetState")) {
          return reinterpret_cast<XInputGetStateFn>(plain);
        }
      }
    }
    return nullptr;
  }();
  return fn;
}

class XInputBackend : public HostGamepad::Backend {
public:
  explicit XInputBackend(DWORD slot)
      : slot_(slot) {}
  bool read(GamepadState &state, bool &changed) override {
    XInputGetStateFn get = xinput_get_state();
    XInputStateRaw raw{};
    if (!get || get(slot_, &raw) != ERROR_SUCCESS) {
      return false;
    }
    if (raw.packet == last_packet_ && have_) {
      return true;
    }
    have_ = true;
    last_packet_ = raw.packet;
    XInputGamepad g{raw.buttons, raw.left_trigger, raw.right_trigger, raw.lx, raw.ly, raw.rx, raw.ry};
    GamepadState s = to_gamepad_state(g);
    changed = changed || s != state;
    state = s;
    return true;
  }

private:
  DWORD slot_;
  DWORD last_packet_{0};
  bool have_{false};
};

class WinmmBackend : public HostGamepad::Backend {
public:
  WinmmBackend(UINT id, UINT range_min, UINT range_max)
      : id_(id)
      , min_(range_min)
      , max_(range_max) {}
  bool read(GamepadState &state, bool &changed) override {
    JOYINFOEX info{};
    info.dwSize = sizeof(info);
    info.dwFlags = JOY_RETURNALL;
    if (joyGetPosEx(id_, &info) != JOYERR_NOERROR) {
      return false;
    }
    WinmmJoystick j{info.dwXpos, info.dwYpos, info.dwZpos, info.dwRpos, info.dwUpos,
                    info.dwVpos, info.dwButtons, info.dwPOV, min_,         max_};
    GamepadState s = to_gamepad_state(j);
    changed = changed || s != state;
    state = s;
    return true;
  }

private:
  UINT id_;
  UINT min_;
  UINT max_;
};
} // namespace

static std::vector<HostGamepad::DeviceInfo> list_devices() {
  std::vector<HostGamepad::DeviceInfo> out;
  if (XInputGetStateFn get = xinput_get_state()) {
    for (DWORD slot = 0; slot < 4; slot++) {
      XInputStateRaw raw{};
      if (get(slot, &raw) == ERROR_SUCCESS) {
        out.push_back({"xinput:" + std::to_string(slot),
                       "XInput controller " + std::to_string(slot), true});
      }
    }
  }
  const UINT count = joyGetNumDevs();
  for (UINT id = 0; id < count; id++) {
    JOYINFOEX info{};
    info.dwSize = sizeof(info);
    info.dwFlags = JOY_RETURNALL;
    if (joyGetPosEx(id, &info) != JOYERR_NOERROR) {
      continue;
    }
    JOYCAPSA caps{};
    std::string name = "joystick " + std::to_string(id);
    if (joyGetDevCapsA(id, &caps, sizeof(caps)) == JOYERR_NOERROR && caps.szPname[0]) {
      name = caps.szPname;
    }
    out.push_back({"winmm:" + std::to_string(id), name, caps.wNumButtons >= 4});
  }
  return out;
}

static std::unique_ptr<HostGamepad::Backend> open_device(const HostGamepad::DeviceInfo &d) {
  if (d.id.rfind("xinput:", 0) == 0) {
    return std::make_unique<XInputBackend>(static_cast<DWORD>(std::stoul(d.id.substr(7))));
  }
  if (d.id.rfind("winmm:", 0) == 0) {
    const UINT id = static_cast<UINT>(std::stoul(d.id.substr(6)));
    JOYCAPSA caps{};
    UINT lo = 0, hi = 65535;
    if (joyGetDevCapsA(id, &caps, sizeof(caps)) == JOYERR_NOERROR && caps.wXmax > caps.wXmin) {
      lo = caps.wXmin;
      hi = caps.wXmax;
    }
    return std::make_unique<WinmmBackend>(id, lo, hi);
  }
  return nullptr;
}

#else // macOS and others: not supported yet

static std::vector<HostGamepad::DeviceInfo> list_devices() { return {}; }

static std::unique_ptr<HostGamepad::Backend> open_device(const HostGamepad::DeviceInfo &) {
  return nullptr;
}

#endif

std::vector<HostGamepad::DeviceInfo> HostGamepad::list() { return list_devices(); }

HostGamepad::HostGamepad(const Config &config)
    : BaseComponent("HostGamepad", config.log_level)
    , config_(config) {
#if !defined(__linux__) && !defined(_WIN32)
  logger_.warn("HostGamepad is not supported on this platform yet");
#endif
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  try_open();
}

HostGamepad::~HostGamepad() { close(); }

bool HostGamepad::try_open() {
  next_try_ = std::chrono::steady_clock::now() + config_.reconnect_period;
  for (const auto &d : list_devices()) {
    if (!matches(d, config_.device)) {
      continue;
    }
    if (auto b = open_device(d)) {
      backend_ = std::move(b);
      device_ = d;
      logger_.info("opened {} ({})", d.name, d.id);
      return true;
    }
  }
  logger_.debug("no controller matching '{}'", config_.device);
  return false;
}

void HostGamepad::close() {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  backend_.reset();
  device_.reset();
  state_ = {};
}

bool HostGamepad::poll() {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  if (!backend_) {
    if (std::chrono::steady_clock::now() < next_try_ || !try_open()) {
      return false;
    }
  }
  bool changed = false;
  if (!backend_->read(state_, changed)) {
    logger_.warn("{} ({}) is gone", device_ ? device_->name : "controller",
                 device_ ? device_->id : "");
    const bool was_idle = state_ == GamepadState{};
    close();
    next_try_ = std::chrono::steady_clock::now() + config_.reconnect_period;
    return !was_idle; // released and centred now
  }
  return changed;
}

bool HostGamepad::connected() const {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  return backend_ != nullptr;
}

std::optional<HostGamepad::DeviceInfo> HostGamepad::device() const {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  return device_;
}

GamepadState HostGamepad::state() const {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  return state_;
}

} // namespace espp
