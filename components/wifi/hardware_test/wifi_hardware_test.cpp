// Hardware tests of espp::Wifi, espp::WifiSta and espp::WifiAp with the board's
// own radio. They need no access point: they scan, start and stop stations and
// access points, and connect to an SSID that does not exist. The connection
// test runs only with CONFIG_ESPP_HW_TEST_WIFI_SSID set
// (components/wifi/hardware_test/Kconfig). esp-wifi keeps its configuration
// in RAM only (nothing is written to the NVS), and the last test case leaves
// the Wi-Fi stack deinitialized. See test/hardware/README.md.
#include <doctest/doctest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <iterator>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <esp_heap_caps.h>
#include <esp_wifi.h>

#include "nvs.hpp"
#include "wifi.hpp"

using namespace std::chrono_literals;

namespace {

// an SSID no access point should have: connecting to it fails after a scan
constexpr const char *kMissingSsid = "espp-hw-test-no-such-ap";
// the access point the AP tests start (WPA2, so nobody joins it by accident)
constexpr const char *kApSsid = "espp-hw-test-ap";
constexpr const char *kApPassword = "espp-hw-test-pw";

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

int64_t ms_since(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() -
                                                               start)
      .count();
}

// What esp-wifi reports through its events: whether the station and the
// access point interfaces are started, and how often the station started.
struct WifiEvents {
  std::atomic<bool> sta_started{false};
  std::atomic<bool> ap_started{false};
  std::atomic<int> sta_starts{0};
  esp_event_handler_instance_t instance{nullptr};

  static void handler(void *arg, esp_event_base_t, int32_t id, void *) {
    auto *self = static_cast<WifiEvents *>(arg);
    switch (id) {
    case WIFI_EVENT_STA_START:
      self->sta_started = true;
      self->sta_starts++;
      break;
    case WIFI_EVENT_STA_STOP:
      self->sta_started = false;
      break;
    case WIFI_EVENT_AP_START:
      self->ap_started = true;
      break;
    case WIFI_EVENT_AP_STOP:
      self->ap_started = false;
      break;
    default:
      break;
    }
  }
};

WifiEvents events;

template <typename Predicate> bool wait_for(Predicate done, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() >= deadline)
      return false;
    std::this_thread::sleep_for(20ms);
  }
  return true;
}

// Whether an interface is started: its START event came, it was not stopped,
// and the mode still enables it.
bool sta_running() {
  wifi_mode_t m = WIFI_MODE_NULL;
  esp_wifi_get_mode(&m);
  return events.sta_started && (m == WIFI_MODE_STA || m == WIFI_MODE_APSTA);
}
bool ap_running() {
  wifi_mode_t m = WIFI_MODE_NULL;
  esp_wifi_get_mode(&m);
  return events.ap_started && (m == WIFI_MODE_AP || m == WIFI_MODE_APSTA);
}

// Whether esp-wifi is (or becomes, within a second: events are asynchronous)
// started / stopped.
bool wifi_started() {
  return wait_for([] { return sta_running() || ap_running(); }, 1000ms);
}
bool wifi_stopped() {
  return wait_for([] { return !sta_running() && !ap_running(); }, 1000ms);
}

// The Wi-Fi stack, initialized (again, if a test case deinitialized it), with
// esp-wifi's configuration kept in RAM so the tests write nothing to flash,
// stopped and in no mode (WIFI_MODE_NULL). A destroyed station or access point
// leaves WIFI_MODE_NULL itself (the test cases below check that); setting it
// here keeps a failed test case from leaking its mode into the next one.
espp::Wifi &wifi() {
  static bool nvs_ready = false;
  if (!nvs_ready) {
    // esp-wifi needs the NVS initialized
    espp::Nvs nvs;
    std::error_code ec;
    nvs.init(ec);
    REQUIRE_FALSE(ec);
    nvs_ready = true;
  }
  auto &w = espp::Wifi::get();
  REQUIRE(w.init()); // also creates the default event loop
  if (events.instance == nullptr) {
    REQUIRE(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &WifiEvents::handler,
                                                &events, &events.instance) == ESP_OK);
  }
  REQUIRE(w.set_storage(WIFI_STORAGE_RAM));
  REQUIRE(wifi_stopped());
  REQUIRE(esp_wifi_set_mode(WIFI_MODE_NULL) == ESP_OK);
  events.sta_started = false;
  events.ap_started = false;
  return w;
}

wifi_mode_t mode() {
  wifi_mode_t m = WIFI_MODE_NULL;
  REQUIRE(esp_wifi_get_mode(&m) == ESP_OK);
  return m;
}

std::string ssid_of(const wifi_ap_record_t &record) {
  return std::string(reinterpret_cast<const char *>(record.ssid),
                     strnlen(reinterpret_cast<const char *>(record.ssid), sizeof(record.ssid)));
}

void report(const std::vector<wifi_ap_record_t> &records) {
  for (size_t i = 0; i < records.size() && i < 5; i++) {
    MESSAGE("  '" << ssid_of(records[i]) << "' channel " << int(records[i].primary) << ", "
                  << int(records[i].rssi) << " dBm");
  }
}

// Counts a station's callbacks, and the ones that came after it was destroyed.
struct CallbackProbe {
  std::atomic<bool> destroyed{false};
  std::atomic<int> connected{0};
  std::atomic<int> disconnected{0};
  std::atomic<int> got_ip{0};
  std::atomic<int> after_destruction{0};

  void count(std::atomic<int> &counter) {
    counter++;
    if (destroyed)
      after_destruction++;
  }
};

espp::WifiSta::Config sta_config(const std::shared_ptr<CallbackProbe> &probe,
                                 const std::string &ssid = kMissingSsid,
                                 const std::string &password = "", bool auto_connect = true,
                                 size_t retries = 0) {
  return {
      .ssid = ssid,
      .password = password,
      .num_connect_retries = retries,
      .auto_connect = auto_connect,
      .on_connected = [probe]() { probe->count(probe->connected); },
      .on_disconnected = [probe]() { probe->count(probe->disconnected); },
      .on_got_ip = [probe](ip_event_got_ip_t *) { probe->count(probe->got_ip); },
      .log_level = espp::Logger::Verbosity::WARN,
  };
}

espp::WifiAp::Config ap_config() {
  return {.ssid = kApSsid,
          .password = kApPassword,
          .channel = 6,
          .log_level = espp::Logger::Verbosity::WARN};
}

} // namespace

TEST_CASE("a station scans for networks, repeatedly, without leaking the scan results (#995)") {
  wifi();
  auto probe = std::make_shared<CallbackProbe>();
  espp::WifiSta sta(sta_config(probe, kMissingSsid, "", /*auto_connect=*/false));
  CHECK(mode() == WIFI_MODE_STA);
  CHECK(wifi_started());

  auto start = std::chrono::steady_clock::now();
  auto records = sta.scan(20);
  MESSAGE("first scan: " << records.size() << " networks in " << ms_since(start) << " ms");
  report(records);
  CHECK(records.size() <= 20);

  const size_t before = free_heap();
  // a scan that returns no records must still free esp-wifi's list of them
  std::vector<wifi_ap_record_t> none;
  CHECK(espp::WifiSta::scan_networks(none, 0, false) == ESP_OK);
  CHECK(none.empty());
  start = std::chrono::steady_clock::now();
  std::vector<wifi_ap_record_t> again;
  CHECK(espp::WifiSta::scan_networks(again, 20, true) == ESP_OK);
  MESSAGE("scan with hidden networks: " << again.size() << " networks in " << ms_since(start)
                                        << " ms");
  CHECK(again.size() <= 20);
  again.clear();
  again.shrink_to_fit();
  records = sta.scan(5);
  CHECK(records.size() <= 5);
  records.clear();
  records.shrink_to_fit();
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 3 more scans: " << after << " B");
  CHECK(after + 1024 >= before);

  // the station never tried to connect
  CHECK_FALSE(sta.is_connected());
  CHECK(probe->connected == 0);
  CHECK(probe->got_ip == 0);
}

TEST_CASE("Wifi::scan starts a stopped Wi-Fi only for the scan, without creating a station "
          "(#995)") {
  auto &w = wifi();
  // nothing running, in each mode a stopped Wi-Fi can be in (a destroyed
  // station leaves WIFI_MODE_STA)
  for (wifi_mode_t m : {WIFI_MODE_NULL, WIFI_MODE_STA}) {
    REQUIRE(esp_wifi_set_mode(m) == ESP_OK);
    const int starts = events.sta_starts;
    const auto start = std::chrono::steady_clock::now();
    auto records = w.scan(10);
    MESSAGE("Wifi::scan in mode " << int(m) << ": " << records.size() << " networks in "
                                  << ms_since(start) << " ms");
    report(records);
    CHECK(records.size() <= 10);
    CHECK(events.sta_starts == starts + 1); // the station was started for the scan
    CHECK(wifi_stopped());                  // and stopped again
    CHECK(mode() == m);                     // in the mode it was in
    CHECK(w.get_sta() == nullptr);          // and no station object was made
  }
}

TEST_CASE("a station can be created and destroyed repeatedly, with its events in flight, "
          "without leaking or calling back after destruction (#992)") {
  wifi();
  auto probe = std::make_shared<CallbackProbe>();
  // auto_connect: starting the station posts STA_START, whose handler starts
  // connecting (a scan for the missing SSID); destroying it after various
  // delays stops Wi-Fi in the middle of that, with events still queued
  const std::chrono::milliseconds delays[] = {0ms, 1ms, 5ms, 20ms, 50ms, 150ms};
  auto cycle = [&](std::chrono::milliseconds delay) {
    probe->destroyed = false;
    {
      espp::WifiSta sta(sta_config(probe));
      std::this_thread::sleep_for(delay);
    }
    probe->destroyed = true;
  };
  cycle(0ms); // the first ones may allocate state that stays (event loop, buffers)
  cycle(50ms);
  std::this_thread::sleep_for(300ms);
  const size_t before = free_heap();
  const auto start = std::chrono::steady_clock::now();
  for (int round = 0; round < 3; round++) {
    for (auto delay : delays) {
      cycle(delay);
    }
  }
  const auto took = ms_since(start);
  std::this_thread::sleep_for(500ms); // let queued events be dispatched
  const size_t after = free_heap();
  MESSAGE(3 * std::size(delays) << " stations created and destroyed in " << took
                                << " ms; free heap before " << before << " B, after " << after
                                << " B");
  CHECK(after + 1024 >= before);
  CHECK(probe->after_destruction == 0);
  CHECK(probe->connected == 0);
  CHECK(wifi_stopped());
}

TEST_CASE("connecting to a missing access point retries, then reports the failure once") {
  wifi();
  auto probe = std::make_shared<CallbackProbe>();
  {
    const auto start = std::chrono::steady_clock::now();
    espp::WifiSta sta(sta_config(probe, kMissingSsid, "", true, /*retries=*/1));
    CHECK(wait_for([&] { return probe->disconnected > 0; }, 20s));
    MESSAGE("on_disconnected after " << ms_since(start) << " ms (1 retry)");
    std::this_thread::sleep_for(500ms);
    CHECK(probe->disconnected == 1);
    CHECK(probe->connected == 0);
    CHECK(probe->got_ip == 0);
    CHECK_FALSE(sta.is_connected());
  }
  probe->destroyed = true;
  std::this_thread::sleep_for(200ms);
  CHECK(probe->after_destruction == 0);
}

TEST_CASE("a scan while the station is connecting waits for the attempt instead of failing "
          "(#995)") {
  wifi();
  auto probe = std::make_shared<CallbackProbe>();
  espp::WifiSta sta(sta_config(probe));
  std::this_thread::sleep_for(100ms); // STA_START handled: the connection attempt is running
  const auto start = std::chrono::steady_clock::now();
  std::vector<wifi_ap_record_t> records;
  const esp_err_t err = espp::WifiSta::scan_networks(records, 10, false);
  const auto took = ms_since(start);
  MESSAGE("scan during the connection attempt: " << esp_err_to_name(err) << ", " << records.size()
                                                 << " networks in " << took << " ms");
  CHECK(err == ESP_OK);
  CHECK(took <
        std::chrono::duration_cast<std::chrono::milliseconds>(espp::WifiSta::SCAN_BUSY_TIMEOUT)
                .count() +
            5000);
  // the attempt was not disturbed: it failed (missing SSID) and said so
  CHECK(wait_for([&] { return probe->disconnected > 0; }, 15s));
}

TEST_CASE("an access point can be started and stopped repeatedly, and Wifi::scan keeps it "
          "running (#995)") {
  auto &w = wifi();
  auto cycle = [] {
    espp::WifiAp ap(ap_config());
    CHECK(mode() == WIFI_MODE_AP);
    CHECK(ap.get_ssid() == kApSsid);
    CHECK_FALSE(ap.get_mac_address_string().empty());
    CHECK(ap.get_num_connected_stations() == 0);
  };
  cycle(); // warm up
  std::this_thread::sleep_for(200ms);
  const size_t before = free_heap();
  for (int i = 0; i < 6; i++)
    cycle();
  std::this_thread::sleep_for(300ms);
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 6 more APs: " << after << " B");
  CHECK(after + 1024 >= before);

  {
    espp::WifiAp ap(ap_config());
    REQUIRE(mode() == WIFI_MODE_AP);
    const auto start = std::chrono::steady_clock::now();
    auto records = w.scan(10);
    MESSAGE("Wifi::scan with the AP running: " << records.size() << " networks in "
                                               << ms_since(start) << " ms");
    // the scan enabled the station interface (APSTA) only for itself
    CHECK(mode() == WIFI_MODE_AP);
    CHECK(ap_running());
    CHECK(ap.get_ssid() == kApSsid);
    CHECK(w.get_sta() == nullptr);
  }
  CHECK(wifi_stopped());
  // the destroyed access point removed itself from the mode: a leftover
  // WIFI_MODE_AP made the next station switch to APSTA and start it again
  MESSAGE("mode after destroying the AP: " << int(mode()) << " (0 = NULL, 2 = AP)");
  CHECK(mode() == WIFI_MODE_NULL);
  CHECK(espp::WifiBase::is_initialized()); // initialized, in no mode

  // a station created next runs alone (STA, not APSTA), without the old AP
  {
    auto probe = std::make_shared<CallbackProbe>();
    espp::WifiSta sta(sta_config(probe, kMissingSsid, "", false));
    CHECK(wait_for(sta_running, 1000ms));
    MESSAGE("mode of the next station: " << int(mode()) << " (1 = STA, 3 = APSTA)");
    CHECK(mode() == WIFI_MODE_STA);
    CHECK_FALSE(wait_for(ap_running, 500ms));
  }
  CHECK(wifi_stopped());
  CHECK(mode() == WIFI_MODE_NULL);
}

TEST_CASE("an access point and a station run together, and destroying either one leaves the "
          "other running alone") {
  wifi();
  auto probe = std::make_shared<CallbackProbe>();
  // destroying the access point first, then the station
  {
    auto ap = std::make_unique<espp::WifiAp>(ap_config());
    auto sta = std::make_unique<espp::WifiSta>(sta_config(probe, kMissingSsid, "", false));
    CHECK(mode() == WIFI_MODE_APSTA);
    CHECK(wait_for(sta_running, 1000ms));
    CHECK(wait_for(ap_running, 1000ms));

    ap.reset();
    CHECK(mode() == WIFI_MODE_STA);
    CHECK(wait_for([] { return !ap_running(); }, 1000ms));
    CHECK(sta_running());

    sta.reset();
    CHECK(wifi_stopped());
    MESSAGE("mode after destroying the AP, then the station: " << int(mode()) << " (0 = NULL)");
    CHECK(mode() == WIFI_MODE_NULL);
  }
  // the station first, then the access point
  {
    auto ap = std::make_unique<espp::WifiAp>(ap_config());
    auto sta = std::make_unique<espp::WifiSta>(sta_config(probe, kMissingSsid, "", false));
    CHECK(mode() == WIFI_MODE_APSTA);
    CHECK(wait_for(sta_running, 1000ms));

    sta.reset();
    CHECK(mode() == WIFI_MODE_AP);
    CHECK(wait_for([] { return !sta_running(); }, 1000ms));
    CHECK(ap_running());
    CHECK(ap->get_ssid() == kApSsid);

    ap.reset();
    CHECK(wifi_stopped());
    MESSAGE("mode after destroying the station, then the AP: " << int(mode()) << " (0 = NULL)");
    CHECK(mode() == WIFI_MODE_NULL);
  }
  CHECK(espp::WifiBase::is_initialized()); // initialized, in no mode
  CHECK(probe->connected == 0);
}

TEST_CASE("WifiAp::stop() removes the access point from the mode and start() adds it again") {
  wifi();
  // alone: stop() stops Wi-Fi and clears the mode, start() starts the AP again
  {
    espp::WifiAp ap(ap_config());
    CHECK(wait_for(ap_running, 1000ms));
    CHECK(ap.stop());
    CHECK(wifi_stopped());
    MESSAGE("mode after WifiAp::stop(): " << int(mode()) << " (0 = NULL, 2 = AP)");
    CHECK(mode() == WIFI_MODE_NULL);
    CHECK(ap.start());
    CHECK(mode() == WIFI_MODE_AP);
    CHECK(wait_for(ap_running, 1000ms));
    CHECK(ap.get_ssid() == kApSsid);
  }
  CHECK(wifi_stopped());
  CHECK(mode() == WIFI_MODE_NULL);

  // with a station: stop() keeps the station running, start() adds the AP
  // back (APSTA) instead of starting Wi-Fi in the station's mode
  {
    auto probe = std::make_shared<CallbackProbe>();
    espp::WifiAp ap(ap_config());
    espp::WifiSta sta(sta_config(probe, kMissingSsid, "", false));
    CHECK(mode() == WIFI_MODE_APSTA);
    CHECK(ap.stop());
    CHECK(mode() == WIFI_MODE_STA);
    CHECK(wait_for([] { return !ap_running(); }, 1000ms));
    CHECK(sta_running());
    CHECK(ap.start());
    MESSAGE("mode after WifiAp::start() with a station: " << int(mode())
                                                          << " (1 = STA, 3 = APSTA)");
    CHECK(mode() == WIFI_MODE_APSTA);
    CHECK(wait_for(ap_running, 1000ms));
    CHECK(sta_running());
  }
  CHECK(wifi_stopped());
  CHECK(mode() == WIFI_MODE_NULL);
}

TEST_CASE("the Wifi singleton switches between a station and an access point") {
  auto &w = wifi();
  auto probe = std::make_shared<CallbackProbe>();
  REQUIRE(w.register_sta("hw-sta", sta_config(probe, kMissingSsid, "", false)));
  REQUIRE(w.register_ap("hw-ap", ap_config()));

  REQUIRE(w.switch_to_sta("hw-sta"));
  CHECK(w.is_active_sta());
  CHECK(w.get_active_name() == "hw-sta");
  REQUIRE(w.get_sta() != nullptr);
  CHECK(wifi_started());
  CHECK(mode() == WIFI_MODE_STA);

  // switching gives exactly the AP: the station is stopped and removed from
  // the mode (it used to be only disconnected, which left APSTA)
  REQUIRE(w.switch_to_ap("hw-ap"));
  CHECK(w.is_active_ap());
  CHECK_FALSE(w.is_active_sta());
  REQUIRE(w.get_ap() != nullptr);
  CHECK(w.get_ap()->get_ssid() == kApSsid);
  MESSAGE("mode after switching to the AP: " << int(mode()) << " (2 = AP, 3 = APSTA)");
  CHECK(mode() == WIFI_MODE_AP);
  CHECK(wait_for(ap_running, 1000ms));
  CHECK(wait_for([] { return !sta_running(); }, 1000ms));

  // a scan through the singleton works with its AP active
  auto records = w.scan(5);
  CHECK(records.size() <= 5);
  CHECK(w.is_active_ap());
  CHECK(mode() == WIFI_MODE_AP);

  REQUIRE(w.switch_to_sta("hw-sta"));
  CHECK(w.is_active_sta());
  CHECK_FALSE(w.is_active_ap());
  MESSAGE("mode after switching back to the station: " << int(mode()) << " (1 = STA, 3 = APSTA)");
  CHECK(mode() == WIFI_MODE_STA);
  CHECK(wait_for(sta_running, 1000ms));
  CHECK(wait_for([] { return !ap_running(); }, 1000ms));

  // stopping the active station stops Wi-Fi (it used to only disconnect)
  CHECK(w.stop());
  CHECK(w.get_active_name().empty());
  CHECK(wifi_stopped());
  MESSAGE("mode after Wifi::stop() with the station active: " << int(mode()) << " (0 = NULL)");
  CHECK(mode() == WIFI_MODE_NULL);

  // stopping the active access point stops Wi-Fi too, without a leftover mode
  REQUIRE(w.switch_to_ap("hw-ap"));
  CHECK(mode() == WIFI_MODE_AP);
  CHECK(w.stop());
  CHECK(wifi_stopped());
  MESSAGE("mode after Wifi::stop() with the AP active: " << int(mode()) << " (0 = NULL)");
  CHECK(mode() == WIFI_MODE_NULL);

  REQUIRE(w.switch_to_sta("hw-sta"));
  CHECK(w.is_active_sta());
  CHECK(mode() == WIFI_MODE_STA);

  // a station stopped through the singleton can still connect by itself:
  // connect() enables it again (the attempt fails, the SSID is missing)
  CHECK(w.stop());
  CHECK(mode() == WIFI_MODE_NULL);
  REQUIRE(w.get_sta() != nullptr);
  CHECK(w.get_sta()->connect());
  CHECK(mode() == WIFI_MODE_STA);
  CHECK(wait_for(sta_running, 1000ms));

  CHECK(w.remove_sta("hw-sta"));
  CHECK(w.remove_ap("hw-ap"));
  CHECK(w.get_active_name().empty());
  // deinit destroys the singleton's station and access point
  CHECK(w.deinit());
  CHECK_FALSE(w.is_initialized());
  probe->destroyed = true;
  std::this_thread::sleep_for(200ms);
  CHECK(probe->after_destruction == 0);
}

TEST_CASE("a station connects to the configured access point and stays connected while it scans "
          "(#995)") {
  if (std::strlen(CONFIG_ESPP_HW_TEST_WIFI_SSID) == 0) {
    MESSAGE("no access point configured (CONFIG_ESPP_HW_TEST_WIFI_SSID is empty): skipped");
    return;
  }
  auto &w = wifi();
  auto probe = std::make_shared<CallbackProbe>();
  {
    const auto start = std::chrono::steady_clock::now();
    espp::WifiSta sta(sta_config(probe, CONFIG_ESPP_HW_TEST_WIFI_SSID,
                                 CONFIG_ESPP_HW_TEST_WIFI_PASSWORD, true, /*retries=*/3));
    REQUIRE(wait_for([&] { return probe->got_ip > 0; }, 30s));
    MESSAGE("connected to '" << sta.get_ssid() << "' in " << ms_since(start) << " ms: IP "
                             << sta.get_ip() << ", " << sta.get_rssi() << " dBm, channel "
                             << int(sta.get_channel()));
    CHECK(sta.is_connected());
    CHECK(probe->connected == 1);
    CHECK(sta.get_ssid() == CONFIG_ESPP_HW_TEST_WIFI_SSID);
    CHECK_FALSE(sta.get_ip().empty());

    // #995: scanning used to disconnect the station (and Wifi::scan built and
    // destroyed a temporary station, which stopped Wi-Fi under this one)
    auto records = sta.scan(10);
    MESSAGE("scan while connected: " << records.size() << " networks");
    records = w.scan(10);
    MESSAGE("Wifi::scan while connected: " << records.size() << " networks");
    std::this_thread::sleep_for(1s);
    CHECK(sta.is_connected());
    CHECK(probe->disconnected == 0);
    CHECK(wifi_started());
  }
  probe->destroyed = true;
  std::this_thread::sleep_for(500ms);
  CHECK(probe->after_destruction == 0);
}

TEST_CASE("the Wi-Fi stack can be deinitialized and initialized again (left deinitialized)") {
  auto cycle = [] {
    auto &w = wifi();
    {
      auto probe = std::make_shared<CallbackProbe>();
      espp::WifiSta sta(sta_config(probe, kMissingSsid, "", false));
      CHECK(wifi_started());
    }
    REQUIRE(w.deinit());
    CHECK_FALSE(w.is_initialized());
  };
  cycle(); // warm up
  std::this_thread::sleep_for(200ms);
  const size_t before = free_heap();
  for (int i = 0; i < 3; i++)
    cycle();
  std::this_thread::sleep_for(300ms);
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 3 more init/deinit cycles: " << after
                              << " B");
  CHECK(after + 1024 >= before);
  CHECK_FALSE(espp::Wifi::get().is_initialized());
  // and this file's own event handler goes too
  CHECK(esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, events.instance) ==
        ESP_OK);
  events.instance = nullptr;
}
