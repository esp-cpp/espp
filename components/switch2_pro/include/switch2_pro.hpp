#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "NimBLEDevice.h"
#include "ble_gatt_server.hpp"

#include "base_component.hpp"
#include "high_resolution_timer.hpp"
#include "task.hpp"
#include "timer.hpp"

#include "switch2_pro_pairing.hpp"
#include "switch2_pro_protocol.hpp"
#include "switch2_pro_report.hpp"
#include "switch2_pro_rumble.hpp"

namespace espp {

/// @brief Emulates a Nintendo Switch 2 Pro Controller as a BLE peripheral.
///
/// The Switch 2 uses a proprietary BLE GATT interface (not HID-over-GATT) with
/// a custom pairing handshake (not BLE SMP). This class stands up that GATT
/// tree on top of espp::BleGattServer, advertises with Nintendo manufacturer
/// data, and answers the console's command channel — including the reverse-
/// engineered pairing handshake so a real console will bond with it.
///
/// Status: works on ESP32-C6 (and the other open-NimBLE-controller chips) and on
/// ESP32-S3 (ESP-IDF >= v6.1) — advertising, the custom GATT tree, the 0x15
/// pairing handshake, the full init/calibration command sequence, LL encryption,
/// bond persistence, continuous input-report streaming, reconnect, and
/// wake-from-sleep are all implemented and verified against a real console. The
/// console drives the link at a sub-spec 5 ms interval for sustained input,
/// reconnect, and wake; the S3/C3 get that from ESP-IDF's default-on
/// CONFIG_BT_CTRL_BLE_MIN_CONN_INTERVAL_ENABLE (>= v6.1). The open-NimBLE chips
/// (C6/C61/C2/H2) have no such option yet, so there only the initial pairing
/// handshake works on a stock controller (see the component README).
///
/// \section switch2_pro_ex1 Example
/// \snippet switch2_pro_example.cpp switch2_pro example
class Switch2Pro : public BaseComponent {
public:
  /// Optional application callbacks for the connection/pairing lifecycle and for
  /// rumble. All are optional; leave any null to ignore it. The lifecycle ones
  /// mirror the polling getters (is_connected / is_paired / is_input_streaming)
  /// for an application that would rather be notified than poll from its IO tick.
  /// @note Every callback is invoked from the NimBLE host-task context. Keep
  ///       them short and non-blocking, and never destroy this Switch2Pro from
  ///       one (teardown deinitialises NimBLE from within its own callback).
  struct Callbacks {
    /// A console established the link (before pairing / encryption / input
    /// subscription; see is_input_streaming for when reports actually flow).
    std::function<void()> on_connected{nullptr};
    /// The link dropped; `reason` is the simplified BleGattServer reason.
    std::function<void(BleGattServer::DisconnectReason)> on_disconnected{nullptr};
    /// The 0x15 pairing handshake finished and a bond now exists. Fires on a
    /// fresh pairing, not on a bonded reconnect (which does not re-pair).
    std::function<void()> on_paired{nullptr};
    /// is_input_streaming() changed: true once the console has subscribed to the
    /// input characteristic on an encrypted link (reports are flowing), false
    /// when that stops (e.g. on disconnect).
    std::function<void(bool)> on_input_streaming{nullptr};
    /// The console sent rumble data. Called for every write that carries it, zero
    /// strength included (up to ~200 per second), so dedupe or rate-limit
    /// downstream as needed. The console ends a rumble with zero strength, but
    /// nothing is sent if the link drops first: stop your motors from
    /// on_disconnected too, or time out when this goes quiet.
    std::function<void(const switch2::Pro2Rumble &rumble)> on_rumble{nullptr};
  };

  /// Configuration for the controller.
  struct Config {
    std::string device_name{"Pro Controller"}; ///< BLE advertised name.
    /// If we boot with a saved bond, broadcast the *wake* advertisement (and
    /// re-issue it every wake_interval) until the console connects, so a sleeping
    /// console is woken and reconnects without re-pairing. When false we use the
    /// plain reconnection advertisement (only reconnects an already-awake console).
    bool wake_console_on_boot_enabled{true};
    std::chrono::duration<float> wake_interval{std::chrono::seconds(5)};
    /// Replay captured IMU motion frames in the input reports' motion block. Once
    /// the console enables the IMU feature (it does during standard init), every
    /// report carries a 40-byte motion block. **Off (default): the block is sent
    /// all-zero**, which the console accepts (verified on hardware, and what the
    /// zhantss emulator ships) — fine for games that do not use motion. On: replay
    /// a captured 128-frame resting sequence — but it loops (~2 s at 62 Hz) so its
    /// embedded timestamps jump backwards at the wrap. The driver owns the motion
    /// block, so there is no per-report motion input today; a live-IMU path (a
    /// motion setter on the report) is future work.
    bool imu_motion_enabled{false};
    /// Streaming model. **On (default) = continuous:** send one report every
    /// connection interval with the counter incrementing each time, exactly like
    /// a real controller — verified stable and lag-free on the C6-class chips and
    /// on the ESP32-S3 (ESP-IDF >= v6.1). This is the recommended mode on every
    /// supported target. **Off = on-change:** notify only when the app's
    /// button/stick state changes, plus a low-rate keepalive — an optional
    /// reduced-traffic mode (it was also a workaround for the pre-v6.1 S3 BTDM
    /// tx-servicing stall, now fixed; see README "Known issues").
    bool continuous_streaming_enabled{true};
    /// Continuous-mode send divisor: send one report every Nth connection interval
    /// (1 = every interval, 2 = every other, ...). The resulting rate depends on the
    /// live interval the console chose: at the initial 15 ms, N=1 is ~62 Hz and N=2
    /// ~31 Hz; once the console moves the link to 5 ms, N=1 is ~200 Hz and N=2
    /// ~100 Hz. Diagnostic knob to separate a time-based stall (console
    /// deprioritisation — stalls at the same wall-clock regardless of N) from a
    /// packet-count-based one (our-side tx-credit accumulation — survives ~N×
    /// longer). Ignored in on-change mode.
    uint32_t continuous_stream_divisor{1};
    /// Start in fresh-pairing (discovery) mode even if a bond is stored: init()
    /// erases any persisted bond first, so the controller advertises for a new
    /// pairing instead of reconnecting/waking a previously-bonded console. Use
    /// this to factory-reset the emulated controller at boot without the
    /// load-bond / advertise-reconnect / clear / advertise-discovery flicker.
    bool start_fresh{false};
    /// Optional lifecycle and rumble callbacks (see Callbacks). Default: none (poll instead).
    Callbacks callbacks{};
    Logger::Verbosity log_level{Logger::Verbosity::INFO}; ///< Verbosity of the logger.
  };

  explicit Switch2Pro(const Config &config)
      : BaseComponent("Switch2Pro", config.log_level)
      , device_name_(config.device_name)
      , wake_console_on_boot_enabled_(config.wake_console_on_boot_enabled)
      , wake_interval_(config.wake_interval)
      , imu_motion_enabled_(config.imu_motion_enabled)
      , continuous_streaming_enabled_(config.continuous_streaming_enabled)
      , continuous_stream_divisor_(
            config.continuous_stream_divisor ? config.continuous_stream_divisor : 1)
      , start_fresh_(config.start_fresh)
      , callbacks_(config.callbacks)
      , ble_gatt_server_({.callbacks = {}, .log_level = Logger::Verbosity::WARN}) {}

  /// Stop the input-streaming task on teardown.
  ~Switch2Pro();

  /// Initialize NimBLE, build the custom GATT services, configure security so
  /// the console (not standard SMP) drives pairing, and start advertising.
  /// @return true on success.
  bool init();

  /// Whether the pairing handshake has completed with a console.
  bool is_paired() const { return paired_; }

  /// Whether a console is currently connected (link established; init/input
  /// subscription may still be in progress — see is_input_streaming()).
  bool is_connected() const { return active_conn_handle_ != 0xffff; }

  /// Broadcast the wake advertisement now (e.g. from a button press, matching a
  /// real controller's press-a-button-to-wake-the-console behaviour): embeds the
  /// bonded console's identity address with the wake flag so a sleeping console
  /// powers on and reconnects. Requires a stored bond (from a completed pairing,
  /// this boot or restored from NVS) and no active connection. Returns true if
  /// the advertisement was issued.
  bool wake_console();

  /// Forget the persisted bond and return to fresh-pairing (discovery) mode.
  /// Erases the NVS bond blob (console address + LTK), clears the in-memory bond
  /// state, and — if not currently connected — re-advertises for discovery. Use
  /// this when the console has forgotten the controller (otherwise every boot
  /// stays in reconnect mode and never advertises for a fresh pairing), or to
  /// factory-reset the emulated controller. @return true if the bond was erased
  /// (or none was stored); false if the NVS erase/commit failed.
  bool clear_bond();

  /// Pair with a (new) console WITHOUT forgetting the current one first, the way
  /// a real controller's sync button behaves: advertise for discovery (fresh
  /// pairing) while the stored bond stays in NVS and in NimBLE's security store.
  /// A console that completes the pairing handshake replaces it (the old
  /// console's NimBLE key record is then dropped); if none does, cancel_pairing()
  /// returns to the previous console - and so does a reboot, since NVS is never
  /// touched. With no bond stored this is the same discovery mode clear_bond()
  /// leaves. While pairing, is_paired() is false and bonded_console_address()
  /// empty, exactly as after clear_bond(). Re-enables the automatic re-advertise
  /// a prior stop_advertising() suppressed. A live console link is NOT dropped
  /// (use disconnect() for that); discovery advertising starts once nothing is
  /// connected. Calling it again while pairing restarts the advertisement, keeps
  /// the original bond and leaves a handshake already running on a live link
  /// alone. @return true if discovery advertising is on the air or will start on
  /// the next disconnect; false if advertising failed to start, in which case a
  /// window this call opened is rolled back (the previous bond stays current).
  bool start_pairing();

  /// End a start_pairing() window that no console completed: restore the bond
  /// that was stored when it began (reconnect mode, its LTK re-injected) and,
  /// unless advertising is suppressed by stop_advertising() or a console is
  /// connected, advertise for that console again (passive reconnect variant). An
  /// unfinished handshake on a live link is abandoned: every further pairing step
  /// on that connection, FINALISE included, is rejected until the console
  /// reconnects. The window also ends this way when the previous console itself
  /// reconnects and encrypts during it. @return true if a previous bond was
  /// restored; false if not
  /// pairing, or there was no bond to go back to (discovery mode stays).
  bool cancel_pairing();

  /// Whether a start_pairing() window is open (no console has completed pairing
  /// since, and cancel_pairing() / clear_bond() has not been called).
  bool is_pairing() const { return pairing_; }

  /// Whether the console has subscribed to the input characteristic (0x000e) on an
  /// LL-encrypted connection, i.e. the stream loop is actually sending input
  /// reports. Goes true once the subscribed link is encrypted and false on
  /// disconnect; useful for driving post-connect behaviour (e.g. the
  /// L+R "select this controller" prompt) from the application.
  bool is_input_streaming() const {
    return input_subscribed_ && encrypted_ && active_conn_handle_ != 0xffff;
  }

  /// Whether init() has completed successfully, i.e. the radio is up as this
  /// controller. False before init() and after a failed init(). Lets a host
  /// that manages one BLE personality at a time ask "is the radio mine?"
  /// without tracking it in parallel.
  bool is_initialized() const { return initialized_; }

  /// Whether the controller is currently broadcasting any advertisement
  /// (discovery, reconnect or wake).
  bool is_advertising() const;

  /// Stop advertising now and stop the wake re-advertiser, so no pairing /
  /// reconnect / wake window stays on the air. Also suppresses the automatic
  /// re-advertise that a disconnect would otherwise trigger, so the controller
  /// stays dark until an explicit wake_console() (or a re-init); this makes a
  /// "disconnect() then stop_advertising()" go-dark sequence race-free regardless
  /// of when the disconnect callback runs. Does NOT drop an existing connection
  /// (use disconnect() for that). Safe to call when not advertising.
  void stop_advertising();

  /// Terminate the current console connection, if any. The bond is kept (this
  /// is not clear_bond()); the console can reconnect. @return true if a
  /// disconnect was requested (a connection was live), false if there was none.
  bool disconnect();

  /// The bonded console's stable identity address, if a bond exists (from a
  /// completed pairing this boot or one restored from NVS) — the value the
  /// component uses to recognise the console on reconnect, not the (possibly
  /// rotating) connection address. Lets a host that keeps its own pairing records
  /// name the console. The identity is matched at the application layer (the 0x15
  /// exchange), not via SMP, so its NimBLE address type is not tracked and is
  /// reported as public. @return the address, or nullopt when no bond is stored.
  std::optional<NimBLEAddress> bonded_console_address() const;

  /// Erase the persisted bond (console address + LTK) from NVS WITHOUT a live
  /// instance, for a host that keeps its own pairing list and wants to forget
  /// the stored console while the radio is up as a different personality. Unlike
  /// clear_bond() this touches only NVS — it does not remove any live NimBLE
  /// security record or re-advertise (there may be no stack up) — so the next
  /// Switch2Pro init() simply starts in discovery mode. Requires NVS to be
  /// initialised (nvs_flash_init); if NVS cannot be opened this returns false.
  /// @return true if a bond was erased or none was stored; false on an NVS error.
  static bool erase_stored_bond();

  /// Store the latest controller state. This does NOT send — a driver-owned
  /// streaming task notifies the newest stored report once per connection
  /// interval (continuously, like a real controller), so you can call this as
  /// often as you like (e.g. on every button/stick change) without flooding the
  /// link. Thread-safe.
  void set_input_report(const switch2::Pro2InputReport &report) {
    std::lock_guard<std::mutex> lk(input_mutex_);
    input_report_ = report;
  }

  /// Advertisement variant. Discovery = fresh pairing (zero host addr). Reconnect
  /// = we already have a bond; the paired console's address is embedded so it
  /// recognises us and reconnects (skipping the 0x15 pairing). Wake = like
  /// Reconnect but sets the wake flag to bring a sleeping console back up.
  enum class AdvMode { Discovery, Reconnect, Wake };

protected:
  // --- setup ---
  bool build_gatt();
  void configure_security();
  void configure_callbacks();
  /// `host_addr_le` is the paired console's BD_ADDR in wire (little-endian) order,
  /// embedded verbatim for Reconnect/Wake; ignored for Discovery.
  /// @return true if advertising actually started.
  bool start_advertising(AdvMode mode, const std::array<uint8_t, 6> &host_addr_le = {});
  /// Advertise in the mode appropriate to the current state: Wake (with the stored
  /// console address) if bonded and wake-on-boot is enabled, else Reconnect if
  /// bonded, else Discovery. Takes adv_mutex_.
  /// @return true if advertising actually started.
  bool advertise();
  /// advertise() for a caller that already holds adv_mutex_.
  bool advertise_locked();
  /// Start a periodic timer that re-issues the wake advertisement (via advertise())
  /// every wake_interval_ while disconnected, so a sleeping console keeps getting
  /// nudged until it wakes and reconnects. No-op if already running.
  void start_wake_timer();

  /// Log a byte buffer as hex at debug level (command/response tracing).
  void log_hex(const char *prefix, const uint8_t *data, size_t len);
  /// Log the assigned GATT handles (call after the server has started).
  void log_handle_map();

  // --- command channel ---
  /// Handle a write on a command characteristic. `via_vibration_command` is
  /// true for writes on 0x0016 (pairing/init) which reply on 0x001e, false for
  /// writes on 0x0014 which reply on 0x001a. Parses the 8-byte header and
  /// dispatches, notifying a response.
  void on_command_write(bool via_vibration_command, const uint8_t *data, size_t len);
  /// Decode the rumble data in a write on 0x0012 or 0x0016 and, if it carries any,
  /// pass it to callbacks_.on_rumble.
  void on_rumble_write(std::span<const uint8_t> data);
  void handle_pairing(bool via_vibration_command, uint8_t transport, switch2::PairingSub sub,
                      const uint8_t *payload, size_t len);
  void handle_command(bool via_vibration_command, switch2::Command cmd, uint8_t transport,
                      uint8_t sub, const uint8_t *payload, size_t len);

  /// Build an 8-byte device->host response header + payload and notify it on
  /// the response characteristic matching the request source.
  void send_response(bool via_vibration_command, uint8_t cmd, uint8_t transport, uint8_t sub,
                     uint8_t byte4, uint8_t byte5, const uint8_t *payload, size_t payload_len);
  /// Header-only BLE ACK (byte4=0x10, byte5=0x78, no payload) — matches a real
  /// Pro Controller 2's init-sequence ACKs.
  void send_ack(bool via_vibration_command, uint8_t cmd, uint8_t transport, uint8_t sub);

  /// A bond with one console: who it is and the key its link encrypts with.
  struct Bond {
    uint8_t peer_type{0};               ///< NimBLE peer identity address type
    std::array<uint8_t, 6> peer_val{};  ///< NimBLE peer identity address (wire/little-endian)
    std::array<uint8_t, 6> host_addr{}; ///< console identity from exchange-addresses (wire order)
    std::array<uint8_t, 16> ltk{};      ///< derived during key exchange (A1 ^ B1)
    bool same_peer(const Bond &other) const {
      return peer_type == other.peer_type && peer_val == other.peer_val;
    }
  };

  /// Inject `bond`'s LTK into NimBLE's security store for its peer so the
  /// controller can satisfy the console's link-layer encryption request (the
  /// Switch 2 uses standard LL encryption with the app-derived LTK, not SMP).
  /// @return true if the LTK was written to the store; false on failure (LL
  ///         encryption will then fail and the console will drop the link).
  bool inject_ltk(const Bond &bond);
  /// Persist `bond` to NVS so it survives reboots and the controller can
  /// reconnect/wake without re-pairing. @return true if it was written.
  bool save_bond(const Bond &bond);
  /// Load a persisted bond into bond_. Returns true if one exists.
  bool load_bond();
  /// Reset the live bond to fresh-pairing (discovery) mode: not paired, no
  /// reconnect identity, no pending wake. Caller holds bond_mutex_.
  void reset_bond_locked();
  /// Delete `peer`'s NimBLE security record. NimBLE refuses that (BLE_HS_EBUSY)
  /// while advertising, so advertising is stopped first; the caller holds
  /// adv_mutex_ so nothing restarts it before the caller re-advertises.
  /// @return true if deleted or nothing was stored for the peer.
  bool unpair_peer(uint8_t peer_type, const std::array<uint8_t, 6> &peer_val);
  /// Monotonic microseconds since boot (steady_clock), for the stream telemetry.
  static int64_t now_us();
  /// Our own BT address (6 bytes) for the exchange-addresses reply.
  std::array<uint8_t, 6> local_bt_address() const;

  /// One iteration of the driver-owned streaming task (espp::Task callback):
  /// while the console is subscribed, notify the input report on 0x000e. In
  /// continuous mode (default, Config::continuous_streaming_enabled = true) it
  /// sends one report every connection interval like a real controller; in
  /// on-change mode it sends only when the app state changes plus a low-rate
  /// keepalive. Pacing: the FreeRTOS tick cannot time the console's 5 ms (or
  /// 15 ms) interval accurately, so a HighResolutionTimer (esp_timer) runs at
  /// the live connection interval and wakes this task through pace_cv_; the
  /// task does the (deep) notify on its own 8 KB stack. While idle it polls on
  /// the task's own cv at 10 ms. Started in init(), stopped in the destructor.
  /// @return false to keep the task running.
  bool input_stream_tick(std::mutex &m, std::condition_variable &cv);
  /// Wait for the next pacing tick (or the stop signal). Falls back to a
  /// millisecond timeout so the task can never hang if the timer is not running.
  void wait_for_pace_tick(uint32_t itvl_us);
  /// Send the given input-report snapshot now (the caller passes the exact bytes it
  /// snapshotted under input_mutex_; this adds the counter/rumble/motion fields it
  /// manages), honoring the mbuf backpressure cap. Returns true iff a notification
  /// was actually queued (rc==0); false on a backpressure skip or ENOMEM. Called by
  /// input_stream_tick().
  bool send_input_report(const std::array<uint8_t, switch2::Pro2InputReport::SIZE> &report_data);
  /// On-change keepalive: send a report at least this often (in connection
  /// intervals) even when the app state is unchanged, so the console keeps seeing
  /// the controller as active. ~10 intervals ≈ 150 ms at 15 ms.
  static constexpr uint32_t kKeepaliveIntervals = 10;
  /// Compact one-line dump of every NimBLE mempool's free/total(low-water) — the
  /// authoritative "is the tx pool actually draining back?" signal for the wedge.
  std::string pool_stats();
  /// Real backpressure: true iff the host msys_1 mbuf pool has fewer than
  /// kMaxOutstandingMbufs blocks currently un-drained (outstanding = total-free).
  /// This is the TRUE over-air-completion signal — unlike notify_in_flight_, which
  /// is decremented at host→controller handoff and so never reflects the backlog.
  bool msys1_headroom();
  /// Max input-report mbufs allowed un-drained at once. Healthy streaming holds
  /// ~2 outstanding, so this only ever bites during a backlog — capping latency
  /// (~Nx interval) and guaranteeing the pool never reaches 0 (the ENOMEM wedge).
  static constexpr int kMaxOutstandingMbufs = 8;
  /// Read the live connection interval/latency/PHY and log a line whenever any of
  /// them changes (diagnostic for the pairing->active LL renegotiation).
  void poll_conn_state();
  /// Track CCCD subscribe/unsubscribe so we only stream input when the console
  /// has asked for it (updates input_subscribed_ for the 0x000e characteristic).
  void on_subscribe(NimBLECharacteristic *characteristic, uint16_t sub_value);
  /// Recompute is_input_streaming() and, if it changed since the last report,
  /// invoke callbacks_.on_input_streaming. Called from the subscribe / auth-
  /// complete / disconnect sites that flip the underlying atomics.
  void notify_input_streaming_state();
  /// NimBLE NOTIFY_TX callback for `characteristic`. Maintains diagnostics only:
  /// it decrements notify_in_flight_ and advances the tx-completion telemetry
  /// (tx_completions_/last_tx_complete_us_). It is NOT the stream's backpressure —
  /// send_input_report() gates on the real msys1 mbuf headroom, because NOTIFY_TX
  /// fires at the host->controller handoff (not over-air completion) and so cannot
  /// detect a growing backlog. Do not reinstate NOTIFY_TX-count-based flow control.
  /// @param status NimBLE NOTIFY_TX outcome (0 = transmitted; nonzero = failed
  ///        attempt, e.g. ENOMEM). Completion telemetry only advances on 0.
  void on_notify_tx(NimBLECharacteristic *characteristic, int status);

  friend class ChannelCallbacks;

  std::string device_name_;
  bool wake_console_on_boot_enabled_;
  std::chrono::duration<float> wake_interval_;
  bool imu_motion_enabled_;
  bool continuous_streaming_enabled_; ///< see Config::continuous_streaming_enabled
  uint32_t
      continuous_stream_divisor_; ///< see Config::continuous_stream_divisor (rate-halving probe)
  bool start_fresh_;              ///< see Config::start_fresh (erase any bond in init())
  Callbacks callbacks_;           ///< application callbacks (see Config::callbacks)
  /// Last is_input_streaming() value reported through callbacks_.on_input_streaming,
  /// so the callback fires only on an actual edge. Written/read from the NimBLE
  /// callback thread(s).
  std::atomic<bool> input_streaming_reported_{false};
  /// stop_advertising() latched this: the disconnect callback must NOT auto
  /// re-advertise, so the controller stays off the air until an explicit
  /// wake_console() / re-init. Written by stop_advertising() (app task) and
  /// wake_console() (app task), read by the disconnect callback (host task).
  std::atomic<bool> readvertise_suppressed_{false};
  std::shared_ptr<espp::Timer> wake_timer_; ///< re-issues the wake advertisement until connected
  BleGattServer ble_gatt_server_;

  // Per-characteristic callback objects. NimBLECharacteristic::setCallbacks() only
  // stores the raw pointer and never deletes it, so we own them here (deleted via
  // the virtual base after ble_gatt_server_.deinit() has torn down the
  // characteristics in the destructor).
  std::vector<std::unique_ptr<NimBLECharacteristicCallbacks>> channel_callbacks_;

  // Proprietary GATT characteristics (owned by NimBLE once created).
  NimBLECharacteristic *common_input_{nullptr};
  NimBLECharacteristic *pro2_input_{nullptr};
  NimBLECharacteristic *command_{nullptr};
  NimBLECharacteristic *vibration_command_{nullptr};
  NimBLECharacteristic *command_response1_{nullptr};
  NimBLECharacteristic *command_response2_{nullptr};

  // Pairing state.
  /// Whether the pairing handshake has completed / a bond exists. Written by the
  /// FINALISE callback (host task), read by the public is_paired() getter (app
  /// task) — atomic.
  std::atomic<bool> paired_{false};
  /// Highest completed 0x15 pairing step this connection: 0=none, 1=exchange
  /// addresses, 2=exchange keys, 3=confirm LTK. FINALISE (step 4) is only accepted
  /// when this is 3, so an out-of-order/malformed peer cannot persist a bad bond.
  /// Reset to 0 on each new connection. Guarded by bond_mutex_: each step checks
  /// and advances it in one hold, so cancel_pairing() lands wholly before or
  /// after a step.
  uint8_t pairing_stage_{0};
  /// init() lifecycle: init_attempted_ latches on the first init() call so a retry
  /// after a partial failure is refused (it would rebuild GATT against a live
  /// server); initialized_ is set only on full success and makes a repeat call an
  /// idempotent no-op.
  bool init_attempted_{false};
  bool initialized_{false};
  /// Booted with a stored bond (reconnect, not fresh pair). Written by FINALISE
  /// (host task) / init, read by advertise() and wake_console() (app task) — atomic.
  std::atomic<bool> reconnect_mode_{false};
  /// wake_console() latched: keep the WAKE adv variant on the air until connected.
  /// Written from the app task (wake_console) and the connect callback, read by
  /// advertise() — atomic.
  std::atomic<bool> wake_pending_{false};
  /// One-shot wake-on-boot state: true from boot (when wake_console_on_boot_ and
  /// bonded) until the FIRST successful connection, then cleared so we do NOT keep
  /// waking a console the user later puts to sleep. Read by the wake-timer task and
  /// advertise(), written by the connect callback — atomic. (User-requested wake is
  /// separate: wake_pending_.)
  std::atomic<bool> boot_wake_pending_{false};
  /// Console has enabled input-report notifications (0x000e). Written from the
  /// NimBLE callback thread, read by the streaming thread — atomic to avoid a race.
  std::atomic<bool> input_subscribed_{false};
  /// Link is LL-encrypted (authentication_complete with isEncrypted()). The stream
  /// loop requires this so input is only sent to a paired/encrypted peer, never to a
  /// stranger that merely subscribed. Set on auth-complete, cleared on connect/disconnect.
  std::atomic<bool> encrypted_{false};
  uint8_t report_counter_{0}; ///< input-report sequence (byte 0); +1 per delivered report
  std::atomic<int> notify_in_flight_{0}; ///< queued-but-not-yet-transmitted input notifications
  std::atomic<uint32_t> tx_completions_{
      0};                                 ///< count of NOTIFY_TX completions (flow-control signal)
  std::atomic<uint32_t> enomem_count_{0}; ///< diagnostic: notifies deferred because the tx pool was
                                          ///< full (read cross-thread at disconnect)
  uint32_t motion_idx_{0};                ///< index into kMotionSequence for the replayed IMU block
  std::array<uint8_t, switch2::Pro2InputReport::SIZE>
      last_streamed_{};        ///< exact snapshot we last notified (on-change dedup)
  bool have_streamed_{false};  ///< false until the first report goes out (forces initial send)
  uint32_t idle_intervals_{0}; ///< connection intervals since last send (on-change keepalive)
  uint32_t interval_tick_{0};  ///< continuous-mode interval counter (for the rate divisor)
  // --- tx-wedge diagnostics: localize the ENOMEM stall (our tx drain vs the console) ---
  std::atomic<int64_t> last_tx_complete_us_{
      0};                                   ///< steady_clock µs of the last NOTIFY_TX completion
  std::atomic<int64_t> stream_start_us_{0}; ///< when the current streaming run began (0 = not
                                            ///< started; read cross-thread at disconnect)
  int64_t hb_last_us_{0};                   ///< last heartbeat timestamp
  uint32_t hb_last_completions_{
      0};                      ///< tx_completions_ snapshot at last heartbeat (drain-rate delta)
  uint32_t hb_last_enomem_{0}; ///< enomem_count_ snapshot at last heartbeat
  uint32_t send_attempts_{0};  ///< send_input_report() calls this streaming run
  uint32_t backpressure_skips_{0}; ///< sends deferred because msys_1 had no headroom
  std::atomic<bool> wedge_reported_{
      false}; ///< one-shot guard for the wedge-onset log (read cross-thread at disconnect)
  std::mutex input_mutex_; ///< guards input_report_ (set from app task, read by stream task)
  std::unique_ptr<espp::Task> input_stream_task_; ///< streams input reports once per connection
                                                  ///< interval (input_stream_tick)
  /// esp_timer-backed pacer: fires every connection interval (re-armed when the
  /// console changes the interval) and wakes input_stream_task_ via pace_cv_.
  std::unique_ptr<espp::HighResolutionTimer> pace_timer_;
  uint32_t pace_period_us_{0}; ///< period pace_timer_ is currently armed with (0 = stopped)
  std::mutex pace_mutex_;
  std::condition_variable pace_cv_;
  bool pace_tick_{false};                ///< set by the pacer, consumed by the stream task
  std::atomic<bool> stream_stop_{false}; ///< destructor: unblock the pace wait before Task::stop()
  // Last-observed link state, logged whenever it changes so we can see exactly
  // what the console renegotiates at the pairing->active transition.
  uint16_t last_itvl_{0};
  uint16_t last_latency_{0xffff};
  uint8_t last_tx_phy_{0};
  uint8_t last_rx_phy_{0};
  /// Current connection handle (0xffff = BLE_HS_CONN_HANDLE_NONE). Written from the
  /// NimBLE connect/disconnect callbacks, read by the streaming/timer threads — atomic.
  std::atomic<uint16_t> active_conn_handle_{0xffff};
  /// Serialises choosing and starting an advertisement against the bond-state
  /// transitions that change which one is right. advertise() (disconnect
  /// callback, wake timer), wake_console(), start/cancel_pairing() and
  /// clear_bond() hold it, so a wake tick that snapshotted the old bond cannot put
  /// that advertisement back on the air after a transition, and nothing restarts
  /// advertising while a NimBLE key record is deleted. Lock order: adv_mutex_,
  /// then bond_mutex_. Never held while joining the wake timer.
  std::mutex adv_mutex_;
  /// Guards the bond / session identity and the pairing window below. Written
  /// by the pairing handler (NimBLE host task), load_bond / clear_bond /
  /// start_pairing / cancel_pairing (init, host task, app task) and read by
  /// advertise() / wake_console() (host task, wake timer, app task). Holders copy
  /// what they need and call NimBLE after releasing it; a transition changes the
  /// fields together with reconnect_mode_ / paired_ / pairing_ in one hold, so a
  /// reader never sees a half-changed bond.
  mutable std::mutex bond_mutex_;
  Bond bond_{}; ///< the current bond (all zero in discovery mode)
  /// Handshake scratch: the console identity and LTK of a pairing in progress.
  /// Committed into bond_ only by an accepted FINALISE, so start_pairing(),
  /// cancel_pairing() and a restarted handshake never see or clobber each other.
  std::array<uint8_t, 6> pending_host_addr_{};
  std::array<uint8_t, 16> pending_ltk_{};
  /// cancel_pairing() abandoned the handshake on the current link: reject every
  /// further step on it. Cleared on each new connection.
  bool handshake_closed_{false};
  /// The bond that was current when start_pairing() began: what cancel_pairing()
  /// restores, and whose NimBLE key record a completed pairing with a different
  /// console drops.
  std::optional<Bond> kept_bond_;
  /// A start_pairing() window is open. Written under bond_mutex_; atomic so
  /// is_pairing() can read it without the lock.
  std::atomic<bool> pairing_{false};
  uint8_t feature_mask_{switch2::PRO2_FEATURE_MASK};
  /// Features the console has actually enabled via FEATURE_SELECT (0x0c). The
  /// input report must reflect these: rumble (bit 5) sets report byte 0x0B to
  /// 0x38, and IMU (bit 2) makes us stream the 40-byte motion block — the
  /// console enables both (mask 0x2f) and discards reports that omit them.
  /// Written from the FEATURE_SELECT command handler (callback thread), read by the
  /// streaming thread when building each report — atomic.
  std::atomic<uint8_t> enabled_features_{0};

  switch2::Pro2InputReport input_report_{};
};

} // namespace espp
