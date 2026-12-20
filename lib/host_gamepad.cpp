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
[[maybe_unused]] std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

/// Lower case, letters and digits only: "X-Box 360 pad" -> "xbox360pad".
std::string folded(const std::string &s) {
  std::string out;
  for (unsigned char c : s) {
    if (std::isalnum(c)) {
      out.push_back(static_cast<char>(std::tolower(c)));
    }
  }
  return out;
}

/// Whether a device answers to a Config::device: its id, or part of its name
/// (any case; spaces and punctuation ignored, so "xbox" finds "X-Box 360 pad").
bool matches(const HostGamepad::DeviceInfo &d, const std::string &wanted) {
  if (wanted.empty() || d.id == wanted) {
    return true;
  }
  const std::string w = folded(wanted);
  return !w.empty() && folded(d.name).find(w) != std::string::npos;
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
  // a gamepad (BTN_GAMEPAD) may have no stick at all (a d-pad-only retro pad, a
  // right Joy-Con with only ABS_RX / ABS_RY); a joystick needs its stick
  const bool stick = test_bit<ABS_CNT>(caps.abs, ABS_X) && test_bit<ABS_CNT>(caps.abs, ABS_Y);
  if (!(caps.gamepad || (caps.joystick && stick))) {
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

/// The kernel driver behind an event node ("xpad", "hid-steam", "playstation",
/// "hid-generic", ...), from sysfs; empty if it can't be read.
std::string driver_of(const std::string &node) {
  std::error_code ec;
  const auto event = std::filesystem::canonical(node, ec).filename().string();
  if (ec || event.empty()) {
    return {};
  }
  const auto driver = std::filesystem::read_symlink(
      std::filesystem::path("/sys/class/input") / event / "device" / "device" / "driver", ec);
  return ec ? std::string{} : driver.filename().string();
}

class EvdevBackend : public HostGamepad::Backend {
public:
  EvdevBackend(int fd, const EvdevCaps &caps, std::optional<EvdevGamepadDecoder::Layout> layout,
               std::string driver)
      : fd_(fd)
      , caps_(caps)
      , layout_(layout)
      , driver_(std::move(driver)) {}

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
        if (!(e.type == EV_SYN && e.code == SYN_REPORT) && (dropped_ || !configured_)) {
          continue;
        }
        if (dropped_ || !configured_) {
          // the device's first report since it was opened, or the end of a
          // gap: its whole state now. (The rest of this batch is older than
          // that: the snapshot's EVIOCGKEY drops the key events still queued,
          // so a press read here whose release was queued would stick.)
          dropped_ = false;
          if (!configured_) {
            configure();
          } else {
            resync();
          }
          changed = changed || decoder_.state() != state;
          state = decoder_.state();
          break;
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
  /// At the device's first report: its layout, axes and whole state. Not at
  /// open: until a device has sent a report, the kernel's cached axis values
  /// are stale, or zero if it was never opened (usbhid only reads a device
  /// while it is open), and zero is full deflection for a 0..1023 stick.
  void configure() {
    std::array<EvdevGamepadDecoder::AxisInfo, EvdevGamepadDecoder::Abs::COUNT> axes{};
    for (size_t code = 0; code < axes.size(); code++) {
      input_absinfo info{};
      if (test_bit<ABS_CNT>(caps_.abs, code) && ioctl(fd_, EVIOCGABS(code), &info) == 0) {
        axes[code] = {true, info.minimum, info.maximum, info.value};
      }
    }
    decoder_ = EvdevGamepadDecoder(
        layout_.value_or(EvdevGamepadDecoder::detect_layout(axes, caps_.gamepad)));
    for (size_t code = 0; code < axes.size(); code++) {
      if (axes[code].present) {
        decoder_.set_axis_range(static_cast<uint16_t>(code), axes[code].minimum,
                                axes[code].maximum);
      }
    }
    // xpad and hid-steam send BTN_X / BTN_Y by the Xbox labels, not by position
    decoder_.set_xbox_labels(driver_ == "xpad" || driver_ == "hid-steam");
    // xpad sends a d-pad mapped to buttons as BTN_TRIGGER_HAPPY1..4 before kernel
    // 6.17 (the Xbox 360 wireless receiver, along with its hat; dance pads); for
    // any other driver they are extra buttons (the Steam Deck's back buttons, a
    // stick's 17th button on)
    decoder_.set_trigger_happy_dpad(driver_ == "xpad" &&
                                    test_bit<KEY_CNT>(caps_.keys, BTN_TRIGGER_HAPPY1));
    resync();
    configured_ = true;
  }

  /// The device's whole state now: at the first report and after SYN_DROPPED.
  /// Only the axes it has are read: the kernel answers EVIOCGABS for the others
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
  EvdevCaps caps_;
  std::optional<EvdevGamepadDecoder::Layout> layout_;
  std::string driver_;
  EvdevGamepadDecoder decoder_;
  bool configured_{false}; ///< after the device's first report (see configure())
  bool dropped_{false};
};

/// A controller found on a scan, with its node still open if asked to keep it.
struct Found {
  HostGamepad::DeviceInfo info;
  std::string node;
  EvdevCaps caps;
  int fd{-1};
};

/// The controllers among the event nodes. Opening a HID device that nobody
/// has open can block for some tens of milliseconds (usbhid waits for it).
std::vector<Found> scan(size_t *denied, bool keep_open) {
  std::vector<Found> out;
  const auto links = by_id_links();
  for (const auto &node : event_nodes()) {
    const int fd = ::open(node.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      if ((errno == EACCES || errno == EPERM) && denied) {
        ++*denied; // not in the input group (or no udev rule for it)
      }
      continue;
    }
    auto caps = probe(fd);
    if (!caps) {
      ::close(fd);
      continue;
    }
    const auto link = links.find(node);
    Found f{{"evdev:" + (link != links.end() ? link->second : node), caps->name, caps->gamepad},
            node,
            *caps,
            keep_open ? fd : -1};
    if (!keep_open) {
      ::close(fd);
    }
    out.push_back(std::move(f));
  }
  return out;
}
} // namespace

static std::vector<HostGamepad::DeviceInfo> list_devices(size_t *denied) {
  std::vector<HostGamepad::DeviceInfo> out;
  for (auto &f : scan(denied, false)) {
    out.push_back(std::move(f.info));
  }
  return out;
}

/// Open the first controller that matches (the one with prefer's id first, if
/// it is there), without opening it twice. Its DeviceInfo goes in *opened.
static std::unique_ptr<HostGamepad::Backend>
open_matching(const std::string &prefer, const std::string &wanted,
              std::optional<EvdevGamepadDecoder::Layout> layout, size_t *denied,
              HostGamepad::DeviceInfo *opened) {
  auto found = scan(denied, true);
  auto pick = std::find_if(found.begin(), found.end(),
                           [&](const Found &f) { return !prefer.empty() && f.info.id == prefer; });
  if (pick == found.end()) {
    pick = std::find_if(found.begin(), found.end(),
                        [&](const Found &f) { return matches(f.info, wanted); });
  }
  std::unique_ptr<HostGamepad::Backend> backend;
  for (auto it = found.begin(); it != found.end(); ++it) {
    if (it == pick) {
      backend = std::make_unique<EvdevBackend>(it->fd, it->caps, layout, driver_of(it->node));
      *opened = it->info;
    } else {
      ::close(it->fd);
    }
  }
  return backend;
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

/// A GetProcAddress result as a function pointer (through void (*)(), which
/// GCC's -Wcast-function-type accepts).
template <typename Fn> Fn as_function(FARPROC p) {
  return reinterpret_cast<Fn>(reinterpret_cast<void (*)()>(p));
}

XInputGetStateFn xinput_get_state() {
  static XInputGetStateFn fn = []() -> XInputGetStateFn {
    for (const char *dll : {"xinput1_4.dll", "xinput1_3.dll", "xinput9_1_0.dll"}) {
      // from System32 only, not the application's folder or the working directory
      HMODULE m = LoadLibraryExA(dll, nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
      if (!m) {
        continue;
      }
      if (auto ex = GetProcAddress(m, MAKEINTRESOURCEA(100))) {
        return as_function<XInputGetStateFn>(ex);
      }
      if (auto plain = GetProcAddress(m, "XInputGetState")) {
        return as_function<XInputGetStateFn>(plain);
      }
      FreeLibrary(m); // neither export: try the next one
    }
    return nullptr;
  }();
  return fn;
}

/// A WinMM joystick's product name: JOYCAPS' szPname is the driver's ("Microsoft
/// PC-joystick driver"), so read the OEM name the registry keeps for it.
std::string winmm_name(UINT id, const JOYCAPSA &caps) {
  const std::string current = std::string("System\\CurrentControlSet\\Control\\MediaResources\\"
                                          "Joystick\\") +
                              caps.szRegKey + "\\CurrentJoystickSettings";
  for (HKEY top : {HKEY_LOCAL_MACHINE, HKEY_CURRENT_USER}) {
    HKEY key = nullptr;
    if (RegOpenKeyExA(top, current.c_str(), 0, KEY_READ, &key) != ERROR_SUCCESS) {
      continue;
    }
    char oem[256] = {};
    DWORD size = sizeof(oem) - 1;
    const std::string value = "Joystick" + std::to_string(id + 1) + "OEMName";
    const LONG got = RegQueryValueExA(key, value.c_str(), nullptr, nullptr,
                                      reinterpret_cast<LPBYTE>(oem), &size);
    RegCloseKey(key);
    if (got != ERROR_SUCCESS) {
      continue;
    }
    const std::string props = std::string("System\\CurrentControlSet\\Control\\MediaProperties\\"
                                          "PrivateProperties\\Joystick\\OEM\\") +
                              oem;
    if (RegOpenKeyExA(top, props.c_str(), 0, KEY_READ, &key) != ERROR_SUCCESS) {
      continue;
    }
    char name[256] = {};
    size = sizeof(name) - 1;
    const LONG named =
        RegQueryValueExA(key, "OEMName", nullptr, nullptr, reinterpret_cast<LPBYTE>(name), &size);
    RegCloseKey(key);
    if (named == ERROR_SUCCESS && name[0]) {
      return name;
    }
  }
  return caps.szPname[0] ? std::string(caps.szPname) : "joystick " + std::to_string(id);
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
  std::vector<RAWINPUTDEVICELIST> list;
  // (a device that arrives between the count and the list makes the list
  // fail with ERROR_INSUFFICIENT_BUFFER: count again)
  for (int attempt = 0; attempt < 4; attempt++) {
    UINT n = 0;
    if (GetRawInputDeviceList(nullptr, &n, sizeof(RAWINPUTDEVICELIST)) != 0 || n == 0) {
      return out;
    }
    list.resize(n);
    const UINT got = GetRawInputDeviceList(list.data(), &n, sizeof(RAWINPUTDEVICELIST));
    if (got != static_cast<UINT>(-1)) {
      list.resize(got);
      break;
    }
    list.clear();
    if (GetLastError() != ERROR_INSUFFICIENT_BUFFER) {
      return out;
    }
  }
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
        // named so that "xbox" finds it
        out.push_back({"xinput:" + std::to_string(slot),
                       "Xbox controller (XInput " + std::to_string(slot) + ")", true});
      }
    }
  }
  const std::vector<HidDevice> hids = hid_devices();
  // reload the joystick configuration: a device plugged into another port is
  // otherwise JOYERR_UNPLUGGED until something does
  joyConfigChanged(0);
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
    const std::string name = winmm_name(id, caps);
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

#if !defined(__linux__)
/// Open the first controller that matches (the one with prefer's id first, if
/// it is there). Its DeviceInfo goes in *opened.
static std::unique_ptr<HostGamepad::Backend>
open_matching(const std::string &prefer, const std::string &wanted,
              std::optional<EvdevGamepadDecoder::Layout> layout, size_t *denied,
              HostGamepad::DeviceInfo *opened) {
  const auto devices = list_devices(denied);
  std::vector<const HostGamepad::DeviceInfo *> candidates;
  for (const auto &d : devices) {
    if (!prefer.empty() && d.id == prefer) {
      candidates.insert(candidates.begin(), &d);
    } else if (matches(d, wanted)) {
      candidates.push_back(&d);
    }
  }
  for (const auto *d : candidates) {
    if (auto b = open_device(*d, layout)) {
      *opened = *d;
      return b;
    }
  }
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
  // the controller that was open, if it is back; then any other that matches
  DeviceInfo opened;
  if (auto b = open_matching(last_id_, config_.device, config_.layout, &denied, &opened)) {
    backend_ = std::move(b);
    device_ = opened;
    last_id_ = opened.id;
    logger_.info("opened {} ({})", opened.name, opened.id);
    return true;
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
