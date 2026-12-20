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
#include <map>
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

/// The /dev/input/by-id links (stable across replugging, unlike eventN), by
/// the event node each points at.
std::map<std::string, std::string> by_id_links() {
  std::map<std::string, std::string> links;
  std::error_code ec;
  for (const auto &entry : std::filesystem::directory_iterator("/dev/input/by-id", ec)) {
    const std::string link = entry.path().string();
    if (link.find("-event-") == std::string::npos) {
      continue; // the joystick API's jsN links
    }
    std::error_code ec2;
    const auto node = std::filesystem::canonical(entry.path(), ec2);
    if (ec2) {
      continue;
    }
    // a node with several links (one per interface): the shortest
    std::string &slot = links[node.string()];
    if (slot.empty() || link.size() < slot.size()) {
      slot = link;
    }
  }
  return links;
}

class EvdevBackend : public HostGamepad::Backend {
public:
  EvdevBackend(int fd, const EvdevCaps &caps, std::optional<EvdevGamepadDecoder::Layout> layout)
      : fd_(fd) {
    // each axis the device has, with its range and where it rests now
    std::array<EvdevGamepadDecoder::AxisInfo, EvdevGamepadDecoder::Abs::COUNT> axes{};
    for (size_t code = 0; code < axes.size(); code++) {
      input_absinfo info{};
      if (test_bit<ABS_CNT>(caps.abs, code) && ioctl(fd_, EVIOCGABS(code), &info) == 0) {
        axes[code] = {true, info.minimum, info.maximum, info.value};
      }
    }
    decoder_ = EvdevGamepadDecoder(
        layout.value_or(EvdevGamepadDecoder::detect_layout(axes, caps.gamepad)));
    for (size_t code = 0; code < axes.size(); code++) {
      if (axes[code].present) {
        decoder_.set_axis_range(static_cast<uint16_t>(code), axes[code].minimum,
                                axes[code].maximum);
      }
    }
    // with no hat and no d-pad buttons, BTN_TRIGGER_HAPPY1..4 are the d-pad
    // (xpad's dpad_to_buttons); otherwise they are extra buttons (back grips)
    const bool has_hat = axes[ABS_HAT0X].present || axes[ABS_HAT0Y].present;
    bool has_dpad_keys = false;
    for (int code = BTN_DPAD_UP; code <= BTN_DPAD_RIGHT; code++) {
      has_dpad_keys = has_dpad_keys || test_bit<KEY_CNT>(caps.keys, code);
    }
    decoder_.set_trigger_happy_dpad(!has_hat && !has_dpad_keys &&
                                    test_bit<KEY_CNT>(caps.keys, BTN_TRIGGER_HAPPY1));
    resync();
  }

  ~EvdevBackend() override { ::close(fd_); }

  bool read(GamepadState &state, bool &changed) override {
    if (publish_) {
      // where the controls were at open (a throttle at full, a button held):
      // evdev sends no events for that
      publish_ = false;
      changed = changed || decoder_.state() != state;
      state = decoder_.state();
    }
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
  /// The device's whole state now: after opening and after SYN_DROPPED. Only
  /// the axes it has are read: the kernel answers EVIOCGABS for the others
  /// too, with zeros, which would clear the controls they share a mapping with.
  void resync() {
    std::array<unsigned long, bits_to_longs(KEY_CNT)> keys{};
    const bool have_keys = ioctl(fd_, EVIOCGKEY(sizeof(keys)), keys.data()) >= 0;
    decoder_.resync([&](uint16_t code) { return have_keys && test_bit<KEY_CNT>(keys, code); },
                    [&](uint16_t code) -> std::optional<int32_t> {
                      input_absinfo info{};
                      if (ioctl(fd_, EVIOCGABS(code), &info) == 0) {
                        return info.value;
                      }
                      return std::nullopt;
                    });
  }

  int fd_;
  EvdevGamepadDecoder decoder_;
  bool dropped_{false};
  bool publish_{true}; ///< the first read() publishes the state resync() read at open
};
} // namespace

static std::vector<HostGamepad::DeviceInfo> list_devices(size_t *denied) {
  std::vector<HostGamepad::DeviceInfo> out;
  const auto links = by_id_links();
  for (const auto &node : event_nodes()) {
    const int fd = ::open(node.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      if ((errno == EACCES || errno == EPERM) && denied) {
        ++*denied; // not in the input group (or no udev rule for it)
      }
      continue;
    }
    if (auto caps = probe(fd)) {
      const auto link = links.find(node);
      out.push_back(
          {"evdev:" + (link != links.end() ? link->second : node), caps->name, caps->gamepad});
    }
    ::close(fd);
  }
  return out;
}

static std::unique_ptr<HostGamepad::Backend>
open_device(const HostGamepad::DeviceInfo &d, std::optional<EvdevGamepadDecoder::Layout> layout) {
  if (d.id.rfind("evdev:", 0) != 0) {
    return nullptr;
  }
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
  return std::make_unique<EvdevBackend>(fd, *caps, layout);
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
        FreeLibrary(m); // neither export: try the next one
      }
    }
    return nullptr;
  }();
  return fn;
}

/// A HID device as Raw Input lists it.
struct HidDevice {
  uint16_t vid{0};
  uint16_t pid{0};
  uint16_t usage_page{0}; ///< its top-level collection's
  uint16_t usage{0};      ///< 4: joystick, 5: gamepad (usage page 1)
  bool xinput{false};     ///< XInput drives it ("IG_" in its device path)
};

std::vector<HidDevice> hid_devices() {
  std::vector<HidDevice> out;
  UINT n = 0;
  if (GetRawInputDeviceList(nullptr, &n, sizeof(RAWINPUTDEVICELIST)) != 0 || n == 0) {
    return out;
  }
  std::vector<RAWINPUTDEVICELIST> list(n);
  const UINT got = GetRawInputDeviceList(list.data(), &n, sizeof(RAWINPUTDEVICELIST));
  if (got == static_cast<UINT>(-1)) {
    return out;
  }
  list.resize(got);
  for (const auto &d : list) {
    if (d.dwType != RIM_TYPEHID) {
      continue;
    }
    RID_DEVICE_INFO info{};
    info.cbSize = sizeof(info);
    UINT size = sizeof(info);
    if (GetRawInputDeviceInfoA(d.hDevice, RIDI_DEVICEINFO, &info, &size) == static_cast<UINT>(-1)) {
      continue;
    }
    UINT len = 0;
    std::string path;
    if (GetRawInputDeviceInfoA(d.hDevice, RIDI_DEVICENAME, nullptr, &len) == 0 && len > 0) {
      path.resize(len);
      if (GetRawInputDeviceInfoA(d.hDevice, RIDI_DEVICENAME, path.data(), &len) ==
          static_cast<UINT>(-1)) {
        path.clear();
      }
    }
    out.push_back({static_cast<uint16_t>(info.hid.dwVendorId),
                   static_cast<uint16_t>(info.hid.dwProductId), info.hid.usUsagePage,
                   info.hid.usUsage, lower(path).find("ig_") != std::string::npos});
  }
  return out;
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
  WinmmBackend(UINT id, const JOYCAPSA &caps)
      : id_(id) {
    // only what the device has, each axis with its own range; the hat in
    // hundredths of a degree when it can (else only its four directions)
    flags_ = JOY_RETURNALL | ((caps.wCaps & JOYCAPS_POVCTS) ? JOY_RETURNPOVCTS : 0);
    base_.ranges = {{{caps.wXmin, caps.wXmax},
                     {caps.wYmin, caps.wYmax},
                     {caps.wZmin, caps.wZmax},
                     {caps.wRmin, caps.wRmax},
                     {caps.wUmin, caps.wUmax},
                     {caps.wVmin, caps.wVmax}}};
    base_.has = {true,
                 true,
                 (caps.wCaps & JOYCAPS_HASZ) != 0,
                 (caps.wCaps & JOYCAPS_HASR) != 0,
                 (caps.wCaps & JOYCAPS_HASU) != 0,
                 (caps.wCaps & JOYCAPS_HASV) != 0};
    base_.has_pov = (caps.wCaps & JOYCAPS_HASPOV) != 0;
  }
  bool read(GamepadState &state, bool &changed) override {
    JOYINFOEX info{};
    info.dwSize = sizeof(info);
    info.dwFlags = flags_;
    if (joyGetPosEx(id_, &info) != JOYERR_NOERROR) {
      return false;
    }
    WinmmJoystick j = base_;
    j.x = info.dwXpos;
    j.y = info.dwYpos;
    j.z = info.dwZpos;
    j.r = info.dwRpos;
    j.u = info.dwUpos;
    j.v = info.dwVpos;
    j.buttons = info.dwButtons;
    j.pov = info.dwPOV;
    GamepadState s = to_gamepad_state(j);
    changed = changed || s != state;
    state = s;
    return true;
  }

private:
  UINT id_;
  DWORD flags_{JOY_RETURNALL};
  WinmmJoystick base_{}; ///< the ranges and what the device has
};
} // namespace

static std::vector<HostGamepad::DeviceInfo> list_devices(size_t *) {
  std::vector<HostGamepad::DeviceInfo> out;
  if (XInputGetStateFn get = xinput_get_state()) {
    for (DWORD slot = 0; slot < 4; slot++) {
      XInputStateRaw raw{};
      if (get(slot, &raw) == ERROR_SUCCESS) {
        // named so that "xbox" finds it, as it would the WinMM name
        out.push_back({"xinput:" + std::to_string(slot),
                       "Xbox controller (XInput " + std::to_string(slot) + ")", true});
      }
    }
  }
  const std::vector<HidDevice> hids = hid_devices();
  const UINT count = joyGetNumDevs();
  for (UINT id = 0; id < count; id++) {
    JOYINFOEX info{};
    info.dwSize = sizeof(info);
    info.dwFlags = JOY_RETURNALL;
    if (joyGetPosEx(id, &info) != JOYERR_NOERROR) {
      continue;
    }
    JOYCAPSA caps{};
    if (joyGetDevCapsA(id, &caps, sizeof(caps)) != JOYERR_NOERROR) {
      continue;
    }
    // an XInput controller also shows up here, with its triggers combined on
    // one axis: it is listed (and read) through XInput instead
    auto same = [&](const HidDevice &h) { return h.vid == caps.wMid && h.pid == caps.wPid; };
    if (std::any_of(hids.begin(), hids.end(),
                    [&](const HidDevice &h) { return h.xinput && same(h); })) {
      continue;
    }
    const std::string name = caps.szPname[0] ? caps.szPname : "joystick " + std::to_string(id);
    // a gamepad by its HID usage; failing that, one with four buttons and a hat
    const auto hid = std::find_if(hids.begin(), hids.end(), [&](const HidDevice &h) {
      return same(h) && h.usage_page == 0x01 && (h.usage == 0x04 || h.usage == 0x05);
    });
    const bool gamepad = hid != hids.end() ? hid->usage == 0x05
                                           : caps.wNumButtons >= 4 && (caps.wCaps & JOYCAPS_HASPOV);
    out.push_back({"winmm:" + std::to_string(id), name, gamepad});
  }
  return out;
}

static std::unique_ptr<HostGamepad::Backend>
open_device(const HostGamepad::DeviceInfo &d, std::optional<EvdevGamepadDecoder::Layout>) {
  if (d.id.rfind("xinput:", 0) == 0) {
    return std::make_unique<XInputBackend>(static_cast<DWORD>(std::stoul(d.id.substr(7))));
  }
  if (d.id.rfind("winmm:", 0) == 0) {
    const UINT id = static_cast<UINT>(std::stoul(d.id.substr(6)));
    JOYCAPSA caps{};
    if (joyGetDevCapsA(id, &caps, sizeof(caps)) != JOYERR_NOERROR) {
      return nullptr;
    }
    return std::make_unique<WinmmBackend>(id, caps);
  }
  return nullptr;
}

#else // macOS and others: not supported yet

static std::vector<HostGamepad::DeviceInfo> list_devices(size_t *) { return {}; }

static std::unique_ptr<HostGamepad::Backend>
open_device(const HostGamepad::DeviceInfo &, std::optional<EvdevGamepadDecoder::Layout>) {
  return nullptr;
}

#endif

std::vector<HostGamepad::DeviceInfo> HostGamepad::list() { return list_devices(nullptr); }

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
  size_t denied = 0;
  const auto devices = list_devices(&denied);
  // the controller that was open, if it is back; then any other that matches
  std::vector<const DeviceInfo *> candidates;
  for (const auto &d : devices) {
    if (!last_id_.empty() && d.id == last_id_) {
      candidates.insert(candidates.begin(), &d);
    } else if (matches(d, config_.device)) {
      candidates.push_back(&d);
    }
  }
  for (const DeviceInfo *d : candidates) {
    if (auto b = open_device(*d, config_.layout)) {
      backend_ = std::move(b);
      device_ = *d;
      last_id_ = d->id;
      logger_.info("opened {} ({})", d->name, d->id);
      return true;
    }
  }
  if (denied > 0 && !warned_denied_) {
    warned_denied_ = true;
    logger_.warn("no controller found, and {} input device(s) could not be opened: permission "
                 "denied. Add the user to the 'input' group (and log in again), or add a udev "
                 "rule for the controller",
                 denied);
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
