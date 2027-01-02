#include <chrono>
#include <thread>

#include "m5stack-tab5.hpp"

namespace espp {

//////////////////////////////////////////////////////////////////////////
// Battery Monitoring
//////////////////////////////////////////////////////////////////////////

bool M5StackTab5::initialize_battery_monitoring() {
  return initialize_battery_monitoring(BatteryConfig{});
}

bool M5StackTab5::initialize_battery_monitoring(const BatteryConfig &config) {
  logger_.info("Initializing battery monitoring (INA226)");

  std::error_code ec;
  battery_monitor_i2c_device_ = internal_i2c_.add_device<uint8_t>(
      {
          .device_address = 0x41,
          .timeout_ms = static_cast<int>(internal_i2c_.config().timeout_ms),
          .scl_speed_hz = internal_i2c_.config().clk_speed,
          .log_level = espp::Logger::Verbosity::WARN,
      },
      ec);
  if (!battery_monitor_i2c_device_) {
    logger_.error("Could not initialize battery monitor I2C device: {}", ec.message());
    return false;
  }

  // INA226 connected to the internal I2C bus; setup with typical values.
  BatteryMonitor::Config cfg{
      .device_address = 0x41, // NOTE: not the default address, the ES7210 uses 0x40
      .averaging = BatteryMonitor::Avg::AVG_16,
      .bus_conv_time = BatteryMonitor::ConvTime::MS_1_1,
      .shunt_conv_time = BatteryMonitor::ConvTime::MS_1_1,
      .mode = BatteryMonitor::Mode::SHUNT_BUS_CONT,
      .current_lsb = 0.0005f,          // 0.5 mA / LSB
      .shunt_resistance_ohms = 0.005f, // 5 mΩ (adjust if different on board)
      .probe = espp::make_i2c_addressed_probe(battery_monitor_i2c_device_),
      .write = espp::make_i2c_addressed_write(battery_monitor_i2c_device_),
      .read_register = espp::make_i2c_addressed_read_register(battery_monitor_i2c_device_),
      .write_then_read = espp::make_i2c_addressed_write_then_read(battery_monitor_i2c_device_),
      .auto_init = true,
      .log_level = espp::Logger::Verbosity::WARN,
  };

  battery_monitor_ = std::make_shared<BatteryMonitor>(cfg);

  if (!battery_monitor_->initialize(ec) || ec) {
    logger_.error("Battery monitor (INA226) initialization failed: {}", ec.message());
    battery_monitor_.reset();
    return false;
  }

  // The INA226's data registers read as zeros until its first averaged
  // conversion completes (averaging x (bus + shunt conversion time): 35 ms with
  // the settings above), and a 0 V reading looks exactly like an empty battery
  // bay to read_battery_status(). Wait for the first conversion so the first
  // read after this returns is real. The timeout is a generous multiple of the
  // expected time so a slow I2C bus or a busy scheduler does not trip it.
  {
    static constexpr uint32_t conversion_poll_ms = 5;
    static constexpr uint32_t conversion_timeout_factor = 4;
    const uint32_t expected_ms =
        BatteryMonitor::conversion_time_us(cfg.averaging, cfg.bus_conv_time, cfg.shunt_conv_time) /
        1000;
    const uint32_t timeout_ms =
        std::max<uint32_t>(conversion_timeout_factor * expected_ms, 10 * conversion_poll_ms);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    bool ready = false;
    while (!ready && std::chrono::steady_clock::now() < deadline) {
      ready = battery_monitor_->conversion_ready(ec);
      if (ec) {
        break;
      }
      if (!ready) {
        std::this_thread::sleep_for(std::chrono::milliseconds(conversion_poll_ms));
      }
    }
    if (!ready) {
      logger_.warn("Battery monitor (INA226) first conversion not ready after {} ms (expected "
                   "{} ms){}{}",
                   timeout_ms, expected_ms, ec ? ": " : "", ec ? ec.message() : "");
    }
  }

  // Initialize battery status with default values, and the state of charge
  // estimate for the NP-F550: two Li-ion cells in series (2S1P)
  {
    std::lock_guard<std::mutex> lock(battery_mutex_);
    auto soc_config = BatteryLion::default_config({
        .num_cells = 2,
        .capacity_mah = config.capacity_mah,
        .internal_resistance_ohm = config.internal_resistance_ohm,
    });
    // The IP2326 ends a charge with the pack relaxing to ~4.13 V a cell (8.27 V
    // measured), ~94 % on the generic Li-ion curve: hold 100 % down to 90 %
    soc_config.full_hold_percent = 90.0f;
    battery_soc_ = std::make_unique<Battery>(soc_config);
    charging_seen_ = false;
    battery_status_ = {.voltage_v = 0.0f,
                       .current_ma = 0.0f,
                       .power_mw = 0.0f,
                       .charge_percent = 0.0f,
                       .is_charging = false,
                       .is_present = false};
  }

  battery_monitoring_initialized_ = true;
  logger_.info("Battery monitoring initialized");
  return true;
}

M5StackTab5::BatteryStatus M5StackTab5::get_battery_status() const { return battery_status_; }

bool M5StackTab5::update_battery_status() {
  if (!battery_monitoring_initialized_) {
    return false;
  }

  if (!battery_monitor_) {
    return false;
  }

  // The INA226 sits on the pack line. With no NP-F550 in the bay it reads the
  // IP2326 charger's output, not a pack (measured on a Tab5, ~0 mA throughout):
  // - charging disabled: its open-circuit ~1.9 V;
  // - charging enabled: the charger keeps retrying, and its output pulses up to
  //   the 8.4 V charge voltage for up to ~12 s at a time (a full pack, read
  //   alone) and back down to ~4.4 V or ~1.9 V.
  // A real 2S pack never reads below its protection cut-off (about 5 V), so
  // anything under this is an empty bay, not a flat battery.
  static constexpr float pack_present_min_volts = 5.5f;
  // A reading above that with the charger off is the pack itself, and confirms
  // it until the next reading under the threshold. With the charger on, an
  // unconfirmed reading counts as a pack only after readings with no
  // empty-bay one for longer than the charger's pulses last (up to ~12 s,
  // with ~4 s low phases between them), or while charge current flows into
  // it. A gap between readings longer than a low phase could hide one, so it
  // starts that time over (as does the first reading).
  static constexpr auto pack_settle_time = std::chrono::seconds(20);
  static constexpr auto max_reading_gap = std::chrono::seconds(3);
  static constexpr float pack_charge_current_ma = -20.0f;
  static constexpr float pack_discharge_current_ma = 20.0f;
  // The IP2326 ends a charge at ~185 mA (measured), and the current then falls
  // to ~0 a reading before CHG_STAT drops
  static constexpr float charge_end_max_current_ma = 300.0f;
  // Readings taken while the charger switches (playback pausing it, a request),
  // or this soon after, see its output settling: they neither confirm a pack
  // nor end a charge.
  static constexpr auto charger_settle_time = std::chrono::seconds(1);

  const auto charger_state = [this] {
    std::lock_guard<std::mutex> lock(charging_mutex_);
    return std::pair{charging_requested_ && !charging_paused_for_audio_, charger_changed_at_};
  };
  const auto [charger_on_before, charger_changed_before] = charger_state();

  std::error_code ec;
  std::lock_guard<std::mutex> lock(battery_mutex_);
  // each call sets or clears the error code, so stop at the first error: a voltage
  // that could not be read must not count as 0 V
  float current_a = 0, power_w = 0;
  float vbus = battery_monitor_->bus_voltage_volts(ec);
  if (!ec)
    current_a = battery_monitor_->current_amps(ec);
  if (!ec)
    power_w = battery_monitor_->power_watts(ec);
  if (!ec) {
    logger_.debug("Battery status updated");
    battery_status_.voltage_v = vbus;
    battery_status_.current_ma = current_a * 1000.0f;
    battery_status_.power_mw = power_w * 1000.0f;
    // The charger's status (CHG_STAT) says whether it is charging: not while
    // disabled or paused, not once a charge is done, and not without USB power
    const bool charge_status = get_charging_status();
    const auto now = std::chrono::steady_clock::now();
    const auto [charger_on, charger_changed_at] = charger_state();
    const bool charger_settled = charger_on == charger_on_before &&
                                 charger_changed_at == charger_changed_before &&
                                 now - charger_changed_at >= charger_settle_time;
    if (!last_battery_reading_ || now - *last_battery_reading_ > max_reading_gap) {
      pack_settle_start_ = now;
    }
    last_battery_reading_ = now;
    bool present;
    if (vbus < pack_present_min_volts) {
      present = false;
      pack_confirmed_ = false;
      pack_settle_start_ = now;
    } else if (!charger_on && charger_settled) {
      present = true;
      pack_confirmed_ = true;
    } else {
      // most likely the charger pulsing into an empty bay, unless...
      present = pack_confirmed_ || now - pack_settle_start_ >= pack_settle_time ||
                battery_status_.current_ma < pack_charge_current_ma;
    }
    battery_status_.is_present = present;
    if (battery_status_.is_present) {
      // The voltage alone reads 95-100 % for a much emptier pack as soon as it
      // charges: the estimate takes the rest voltage with the charger off, and
      // counts the charge current while it charges (the INA226 sees the
      // current into the pack; positive here means charging)
      // A charge it ends is complete: CHG_STAT drops while enabled, after
      // charging near the full 8.4 V with the current tapered. Unplugging USB
      // drops it too, mid-charge: then the pack now discharges (and the
      // current had not tapered).
      const bool charging_now = charger_on && charge_status;
      const bool charge_done = charger_on && charger_settled && !charge_status && charging_seen_ &&
                               vbus >= 8.25f &&
                               last_charge_current_ma_ < charge_end_max_current_ma &&
                               battery_status_.current_ma < pack_discharge_current_ma;
      // charging seen: set by charge current, kept while CHG_STAT stays up (the
      // current falls to ~0 a reading before CHG_STAT does)
      charging_seen_ = charging_now && (charging_seen_ || battery_status_.current_ma < -20.0f);
      const auto soc = battery_soc_->update({
          .voltage_v = vbus,
          .charge_current_ma = -battery_status_.current_ma,
          .charger_on = charging_now,
          .charge_complete = charge_done,
      });
      last_charge_current_ma_ = -battery_status_.current_ma;
      battery_status_.charge_percent = soc.soc_percent;
      // only charging if the bit says we are and the current is < -1.0 mA
      battery_status_.is_charging = charge_status && battery_status_.current_ma < -1.0f;
    } else {
      battery_soc_->reset(); // a pack put in next starts a new estimate
      charging_seen_ = false;
      last_charge_current_ma_ = 0.0f;
      battery_status_.charge_percent = 0.0f;
      battery_status_.is_charging = false;
    }
  } else {
    logger_.warn("Battery status not updated: {}", ec.message());
    battery_status_.voltage_v = 0.0f;
    battery_status_.current_ma = 0.0f;
    battery_status_.power_mw = 0.0f;
    battery_status_.charge_percent = 0.0f;
    battery_status_.is_charging = false;
    battery_status_.is_present = false;
  }

  return !ec;
}

M5StackTab5::BatteryStatus M5StackTab5::read_battery_status() {
  if (!update_battery_status()) {
    return {};
  }
  return get_battery_status();
}

void M5StackTab5::set_charging_pause_on_playback_enabled(bool enable) {
  charging_pause_on_playback_enabled_.store(enable, std::memory_order_relaxed);
  if (!enable) {
    resume_charging_after_audio();
  }
}

void M5StackTab5::update_charging_for_audio(bool audio_active) {
  // Runs on the audio playback task once per block (about 60 Hz). The IO
  // expander write happens only on the two transitions; the common case is a
  // clock read and a compare.
  if (!charging_pause_on_playback_enabled_.load(std::memory_order_relaxed)) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (audio_active) {
    audio_last_active_ = now;
    std::lock_guard<std::mutex> lock(charging_mutex_);
    if (!charging_paused_for_audio_) {
      charging_paused_for_audio_ = true;
      if (charging_requested_) {
        set_io_expander_output(0x44, IO44_BIT_CHG_EN, false);
        charger_changed_at_ = now;
      }
    }
    return;
  }
  if (now - audio_last_active_ >= std::chrono::milliseconds(CHARGING_RESUME_DELAY_MS)) {
    resume_charging_after_audio();
  }
}

void M5StackTab5::resume_charging_after_audio() {
  std::lock_guard<std::mutex> lock(charging_mutex_);
  if (charging_paused_for_audio_) {
    charging_paused_for_audio_ = false;
    if (charging_requested_) {
      set_io_expander_output(0x44, IO44_BIT_CHG_EN, true);
      charger_changed_at_ = std::chrono::steady_clock::now();
    }
  }
}

void M5StackTab5::enable_battery_charging(bool enable) {
  // Control charging via IP2326 charge management IC This is done through the
  // PI4IOE5V6408 GPIO expander
  logger_.info("Battery charging {}", enable ? "enabled" : "disabled");
  set_charging_enabled(enable);
}

} // namespace espp
