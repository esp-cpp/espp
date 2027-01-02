#include "ping.hpp"

namespace espp {

Ping::Ping(const Config &config)
    : BaseComponent("Ping", config.log_level) {
  config_ = config;
}

Ping::~Ping() {
  {
    // for good: no callback may start a session any more
    std::lock_guard<std::mutex> slk(state_mutex_);
    stopping_++;
  }
  stop();
  // a callback that has stopped its session may still be running, also if another
  // session was started since
  std::vector<SessionPtr> sessions;
  {
    std::unique_lock<std::mutex> slk(state_mutex_);
    // A stop() of another task may have ended the run() after which this object goes, and
    // not be at its own end yet. (The one that is left is from above)
    state_cv_.wait(slk, [this] { return stopping_ == 1; });
    sessions.swap(previous_sessions_);
  }
  for (const auto &session : sessions) {
    std::lock_guard<std::recursive_mutex> lock(session->mutex);
  }
}

bool Ping::run(std::error_code &ec) { return run_sync(ec); }

bool Ping::run_async(std::error_code &ec) { return start_session(ec) != nullptr; }

Ping::SessionPtr Ping::start_session(std::error_code &ec) {
  {
    std::lock_guard<std::mutex> slk(state_mutex_);
    if (session_active_) {
      ec = std::make_error_code(std::errc::device_or_resource_busy);
      return nullptr;
    }
    if (stopping_ > 0) {
      ec = std::make_error_code(std::errc::operation_canceled);
      return nullptr;
    }
    session_active_ = true;
    stop_requested_ = false;
    // keep the last one as long as its task has it: see the destructor
    std::erase_if(previous_sessions_, [](const SessionPtr &previous) {
      if (previous.use_count() > 1)
        return false;
      std::lock_guard<std::recursive_mutex> lock(previous->mutex); // (nobody else has it)
      return true;
    });
    if (session_)
      previous_sessions_.push_back(std::move(session_));
    session_.reset();
  }
  // reset the stats
  {
    std::lock_guard<std::mutex> clk(stats_mutex_);
    stats_ = Stats{};
    total_ms_ = 0;
  }
  // create a new session
  const SessionPtr session = create_session(ec);
  if (session) {
    session_start_cb_t on_session_start;
    {
      std::lock_guard<std::mutex> clk(config_mutex_);
      on_session_start = config_.callbacks.on_session_start;
    }
    // under the same lock as the other callbacks, so that stop() waits for it, or keeps
    // it from being called
    std::lock_guard<std::recursive_mutex> lock(session->mutex);
    bool stopped = session->owner == nullptr;
    {
      // by a stop() that came before there was a session
      std::lock_guard<std::mutex> slk(state_mutex_);
      stopped = stopped || stop_requested_;
    }
    if (on_session_start && !stopped)
      on_session_start();
  }

  std::lock_guard<std::mutex> slk(state_mutex_);
  if (session && (session_ != session || !session_argument_)) {
    // the callback, or another task, has stopped it
    ec = std::make_error_code(std::errc::operation_canceled);
    return nullptr;
  }
  if (session && stop_requested_) {
    ec = std::make_error_code(std::errc::operation_canceled);
  } else if (session) {
    // the argument belongs to the task of the session from here on: see on_ping_end()
    auto *argument = session_argument_.release();
    esp_err_t err = esp_ping_start(handle_);
    if (err == ESP_OK) {
      ec.clear();
      return session;
    }
    session_argument_.reset(argument); // there is no such task
    logger_.error("esp_ping_start failed: {}", (int)err);
    ec = std::make_error_code(std::errc::io_error);
  }
  session_.reset();
  session_argument_.reset();
  delete_handle();
  session_active_ = false;
  state_cv_.notify_all();
  return nullptr;
}

bool Ping::run_sync(std::error_code &ec) {
  const SessionPtr session = start_session(ec);
  if (!session)
    return false;
  {
    std::unique_lock<std::mutex> slk(state_mutex_);
    // (another task can have stopped it, and have started the next one)
    state_cv_.wait(slk, [&] { return !session_active_ || session_ != session; });
  }
  // a callback that has stopped it may still be running
  std::lock_guard<std::recursive_mutex> lock(session->mutex);
  ec.clear();
  return true;
}

void Ping::stop() {
  {
    // A callback that this waits for may have stopped its session, and be about to start
    // the next one. That must not happen behind the back of this
    std::lock_guard<std::mutex> slk(state_mutex_);
    stopping_++;
  }
  stop_session();
  std::lock_guard<std::mutex> slk(state_mutex_);
  stopping_--;
  state_cv_.notify_all(); // for the destructor, with the lock: this is the last use
}

void Ping::stop_session() {
  SessionPtr session;
  {
    std::lock_guard<std::mutex> slk(state_mutex_);
    session = session_;
    stop_requested_ = true; // for one that is being created
  }
  if (!session)
    return;
  // This waits for a callback that runs, and for another stop(), unless it is called
  // from there. It is held until the end, so that the next one waits for this one:
  // the destructor must not return while on_end is running.
  std::lock_guard<std::recursive_mutex> lock(session->mutex);
  if (session->ended || !session->owner) {
    return; // it has ended by itself, or was stopped. (This may be called from on_end)
  }
  // from here on its callbacks do nothing
  session->owner = nullptr;
  bool was_started = false;
  {
    std::lock_guard<std::mutex> slk(state_mutex_);
    if (session_ != session) {
      return; // start_session() saw stop_requested_ first, and has not started it
    }
    was_started = !session_argument_;
    if (was_started) {
      // its task ends after the current request and the interval. It calls
      // on_ping_end() then, which deletes the argument
      esp_ping_stop(handle_);
    }
    session_argument_.reset();
    delete_handle();
  }
  if (was_started) {
    finish_stats();
    end_cb_t on_end;
    {
      std::lock_guard<std::mutex> clk(config_mutex_);
      on_end = config_.callbacks.on_end;
    }
    if (on_end)
      on_end(get_stats());
  }
  // this was the active one until now, so there cannot be another one yet
  std::lock_guard<std::mutex> slk(state_mutex_);
  session_active_ = false;
  state_cv_.notify_all();
}

bool Ping::is_running() const {
  std::lock_guard<std::mutex> slk(state_mutex_);
  return session_active_;
}

void Ping::set_target_host(std::string_view host) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.target_host.assign(host.data(), host.size());
}

std::string Ping::get_target_host() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.target_host;
}

void Ping::set_count(uint32_t count) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.count = count;
}
uint32_t Ping::get_count() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.count;
}

void Ping::set_interval_ms(uint32_t interval_ms) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.interval_ms = interval_ms;
}
uint32_t Ping::get_interval_ms() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.interval_ms;
}

void Ping::set_timeout_ms(uint32_t timeout_ms) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.timeout_ms = timeout_ms;
}
uint32_t Ping::get_timeout_ms() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.timeout_ms;
}

void Ping::set_data_size(uint32_t data_size) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.data_size = data_size;
}
uint32_t Ping::get_data_size() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.data_size;
}

void Ping::set_ttl(uint8_t ttl) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.ttl = ttl;
}
uint8_t Ping::get_ttl() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.ttl;
}

void Ping::set_tos(uint8_t tos) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.tos = tos;
}
uint8_t Ping::get_tos() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.tos;
}

void Ping::set_task_stack_size(size_t bytes) {
  std::lock_guard<std::mutex> clk(config_mutex_);
  config_.session.task_stack_size = bytes;
}
size_t Ping::get_task_stack_size() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session.task_stack_size;
}

Ping::SessionConfig Ping::get_session_config() const {
  std::lock_guard<std::mutex> clk(config_mutex_);
  return config_.session;
}

std::unique_ptr<cli::Menu> Ping::Menu::get(std::string_view name, std::string_view description) {
  auto menu = std::make_unique<cli::Menu>(std::string(name), std::string(description));
  menu->Insert(
      "ping", {"host"},
      [this](std::ostream &out, const std::string &host) {
        std::error_code ec;
        ping_.get().set_target_host(host);
        if (ping_.get().get_count() == 0) {
          // this waits for the end, so that nobody could enter a command to stop it
          out << "The count is 0, which has no end. Set another one first.\n";
          return;
        }
        bool ok = ping_.get().run_sync(ec);
        if (!ok || ec) {
          out << "Ping failed\n";
        } else {
          out << "Ping complete\n";
        }
      },
      "Run ping to host (default count/interval/timeout)");

  // setters/getters
  menu->Insert(
      "stats",
      [this](std::ostream &out) {
        const auto s = ping_.get().get_stats();
        out << fmt::format("{}\n", s);
      },
      "Show statistics for last completed session");

  menu->Insert(
      "host", [this](std::ostream &out) { out << ping_.get().get_target_host() << "\n"; },
      "Get target host");
  menu->Insert(
      "host", {"hostname"},
      [this](std::ostream &out, const std::string &hostname) {
        ping_.get().set_target_host(hostname);
        out << "OK\n";
      },
      "Set target host");

  menu->Insert(
      "count", [this](std::ostream &out) { out << ping_.get().get_count() << "\n"; },
      "Get ping count");
  menu->Insert(
      "count", {"n"},
      [this](std::ostream &out, uint32_t n) {
        ping_.get().set_count(n);
        out << "OK\n";
      },
      "Set ping count");

  menu->Insert(
      "interval", [this](std::ostream &out) { out << ping_.get().get_interval_ms() << "\n"; },
      "Get interval (ms)");
  menu->Insert(
      "interval", {"ms"},
      [this](std::ostream &out, uint32_t ms) {
        ping_.get().set_interval_ms(ms);
        out << "OK\n";
      },
      "Set interval (ms)");

  menu->Insert(
      "timeout", [this](std::ostream &out) { out << ping_.get().get_timeout_ms() << "\n"; },
      "Get timeout (ms)");
  menu->Insert(
      "timeout", {"ms"},
      [this](std::ostream &out, uint32_t ms) {
        ping_.get().set_timeout_ms(ms);
        out << "OK\n";
      },
      "Set timeout (ms)");

  menu->Insert(
      "size", [this](std::ostream &out) { out << ping_.get().get_data_size() << "\n"; },
      "Get payload size");
  menu->Insert(
      "size", {"bytes"},
      [this](std::ostream &out, uint32_t bytes) {
        ping_.get().set_data_size(bytes);
        out << "OK\n";
      },
      "Set payload size (bytes)");

  menu->Insert(
      "ttl", [this](std::ostream &out) { out << (int)ping_.get().get_ttl() << "\n"; }, "Get TTL");
  menu->Insert(
      "ttl", {"value"},
      [this](std::ostream &out, uint8_t v) {
        ping_.get().set_ttl(v);
        out << "OK\n";
      },
      "Set TTL");

  menu->Insert(
      "tos", [this](std::ostream &out) { out << (int)ping_.get().get_tos() << "\n"; }, "Get TOS");
  menu->Insert(
      "tos", {"value"},
      [this](std::ostream &out, uint8_t v) {
        ping_.get().set_tos(v);
        out << "OK\n";
      },
      "Set TOS");

  menu->Insert(
      "stack", [this](std::ostream &out) { out << ping_.get().get_task_stack_size() << "\n"; },
      "Get ping task stack size");
  menu->Insert(
      "stack", {"bytes"},
      [this](std::ostream &out, size_t bytes) {
        ping_.get().set_task_stack_size(bytes);
        out << "OK\n";
      },
      "Set ping task stack size (bytes)");

  // Show full config
  menu->Insert(
      "config",
      [this](std::ostream &out) {
        auto s = ping_.get().get_session_config();
        out << fmt::format("{}\n", s);
      },
      "Show current session configuration");

  // Set full config in one command
  menu->Insert(
      "config", {"host", "count", "interval_ms", "timeout_ms", "size", "ttl", "tos", "stack"},
      [this](std::ostream &out, const std::string &host, uint32_t count, uint32_t interval_ms,
             uint32_t timeout_ms, uint32_t size, uint8_t ttl, uint8_t tos, size_t stack) {
        ping_.get().set_target_host(host);
        ping_.get().set_count(count);
        ping_.get().set_interval_ms(interval_ms);
        ping_.get().set_timeout_ms(timeout_ms);
        ping_.get().set_data_size(size);
        ping_.get().set_ttl(ttl);
        ping_.get().set_tos(tos);
        ping_.get().set_task_stack_size(stack);
        out << "OK\n";
      },
      "Set session config: host count interval_ms timeout_ms size ttl tos stack");
  return menu;
}

void Ping::on_ping_success(void *h, void *args) {
  const auto session = *static_cast<SessionPtr *>(args);
  std::lock_guard<std::recursive_mutex> lock(session->mutex);
  if (session->owner)
    session->owner->handle_success(h);
}

void Ping::on_ping_timeout(void *h, void *args) {
  const auto session = *static_cast<SessionPtr *>(args);
  std::lock_guard<std::recursive_mutex> lock(session->mutex);
  if (session->owner)
    session->owner->handle_timeout(h);
}

void Ping::on_ping_end(void *, void *args) {
  // this is the last call for the session
  const std::unique_ptr<SessionPtr> argument(static_cast<SessionPtr *>(args));
  const auto session = *argument;
  std::lock_guard<std::recursive_mutex> lock(session->mutex);
  if (session->owner) {
    session->ended = true;
    session->owner->handle_end();
  }
}

void Ping::handle_success(void *h) {
  // (esp_ping has the first two in 16 and 8 bits)
  uint16_t seqno = 0;
  uint8_t ttl = 0;
  uint32_t elapsed_time = 0, data_size = 0;
  esp_ping_get_profile(h, ESP_PING_PROF_SEQNO, &seqno, sizeof(seqno));
  esp_ping_get_profile(h, ESP_PING_PROF_TTL, &ttl, sizeof(ttl));
  esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &elapsed_time, sizeof(elapsed_time));
  esp_ping_get_profile(h, ESP_PING_PROF_SIZE, &data_size, sizeof(data_size));
  // update stats
  {
    std::lock_guard<std::mutex> slk(stats_mutex_);
    stats_.transmitted++;
    stats_.received++;
    total_ms_ += elapsed_time;
    // min is std::numeric_limits<uint32_t>::max() initially, so we can just take min()
    stats_.min_ms = std::min(stats_.min_ms, elapsed_time);
    stats_.max_ms = std::max(stats_.max_ms, elapsed_time);
  }
  // call user callback
  reply_cb_t on_reply;
  {
    std::lock_guard<std::mutex> clk(config_mutex_);
    on_reply = config_.callbacks.on_reply;
  }
  if (on_reply)
    on_reply(seqno, ttl, elapsed_time, data_size);
}

void Ping::handle_timeout(void *h) {
  uint16_t seqno = 0;
  esp_ping_get_profile(h, ESP_PING_PROF_SEQNO, &seqno, sizeof(seqno));
  logger_.debug("Request timed out for seq={}", seqno);
  // update stats
  {
    std::lock_guard<std::mutex> slk(stats_mutex_);
    stats_.transmitted++;
  }
  // call user callback
  timeout_cb_t on_timeout;
  {
    std::lock_guard<std::mutex> clk(config_mutex_);
    on_timeout = config_.callbacks.on_timeout;
  }
  if (on_timeout)
    on_timeout();
}

void Ping::finish_stats() {
  std::lock_guard<std::mutex> slk(stats_mutex_);
  if (stats_.transmitted > 0)
    stats_.loss_pct = 100.0f * (stats_.transmitted - stats_.received) / stats_.transmitted;
  if (stats_.received > 0)
    stats_.avg_ms = static_cast<uint32_t>((total_ms_ + stats_.received / 2) / stats_.received);
}

void Ping::handle_end() {
  logger_.debug("Ping session ended");
  finish_stats();
  // call user callback
  end_cb_t on_end;
  {
    std::lock_guard<std::mutex> clk(config_mutex_);
    on_end = config_.callbacks.on_end;
  }
  if (on_end)
    on_end(get_stats());
  // IMPORTANT: do NOT touch any member once the lock of the session is gone, which
  // on_ping_end() has: a run_sync() or a destructor that waits for it may go on then,
  // and this runs in the esp_ping task.
  std::lock_guard<std::mutex> slk(state_mutex_);
  delete_handle();
  session_active_ = false;
  state_cv_.notify_all();
}

Ping::SessionPtr Ping::create_session(std::error_code &ec) {
  ip_addr_t target = resolve_target(ec);
  if (ec)
    return nullptr;

  esp_ping_config_t ping_config = ESP_PING_DEFAULT_CONFIG();
  {
    std::lock_guard<std::mutex> clk(config_mutex_);
    const auto &s = config_.session;
    ping_config.count = s.count; // 0 is ESP_PING_COUNT_INFINITE
    if (s.interval_ms > 0)
      ping_config.interval_ms = s.interval_ms;
    if (s.timeout_ms > 0)
      ping_config.timeout_ms = s.timeout_ms;
    if (s.data_size > 0)
      ping_config.data_size = s.data_size;
    if (s.ttl > 0)
      ping_config.ttl = s.ttl;
    if (s.tos > 0)
      ping_config.tos = s.tos;
    if (s.task_stack_size > 0)
      ping_config.task_stack_size = s.task_stack_size;
  }
  ping_config.target_addr = target;

  esp_ping_callbacks_t cbs = {};
  cbs.on_ping_success = &Ping::on_ping_success;
  cbs.on_ping_timeout = &Ping::on_ping_timeout;
  cbs.on_ping_end = &Ping::on_ping_end;
  auto session = std::make_shared<Session>();
  session->owner = this;
  auto argument = std::make_unique<SessionPtr>(session);
  cbs.cb_args = argument.get();

  esp_ping_handle_t handle = nullptr;
  esp_err_t err = esp_ping_new_session(&ping_config, &cbs, &handle);
  if (err != ESP_OK) {
    logger_.error("esp_ping_new_session failed: {}", (int)err);
    ec = std::make_error_code(std::errc::io_error);
    return nullptr;
  }
  std::lock_guard<std::mutex> slk(state_mutex_);
  handle_ = handle;
  session_ = session;
  session_argument_ = std::move(argument);
  ec.clear();
  return session;
}

void Ping::delete_handle() {
  if (handle_) {
    // its task frees itself when it sees this
    esp_ping_delete_session(handle_);
    handle_ = nullptr;
  }
}

ip_addr_t Ping::resolve_target(std::error_code &ec) const {
  std::string input_host;
  {
    std::lock_guard<std::mutex> clk(config_mutex_);
    input_host = config_.session.target_host;
  }
  ip_addr_t addr = IPADDR4_INIT(0);
  struct addrinfo *res = NULL;

  // Try dotted-quad first
  ip4_addr_t ip4;
  if (ip4addr_aton(input_host.c_str(), &ip4)) {
    IP_ADDR4(&addr, ip4.addr & 0xFF, (ip4.addr >> 8) & 0xFF, (ip4.addr >> 16) & 0xFF,
             (ip4.addr >> 24) & 0xFF);
    ec.clear();
    return addr;
  }
  // DNS resolve using getaddrinfo
  struct addrinfo hints = {};
  hints.ai_family = AF_INET;
  int r = getaddrinfo(input_host.c_str(), nullptr, &hints, &res);
  if (r == 0 && res && res->ai_addrlen >= sizeof(struct sockaddr_in)) {
    auto *sa = reinterpret_cast<struct sockaddr_in *>(res->ai_addr);
    uint32_t a = ntohl(sa->sin_addr.s_addr);
    IP_ADDR4(&addr, (a >> 24) & 0xFF, (a >> 16) & 0xFF, (a >> 8) & 0xFF, a & 0xFF);
    freeaddrinfo(res);
    ec.clear();
    return addr;
  }
  if (res)
    freeaddrinfo(res);
  ec = std::make_error_code(std::errc::host_unreachable);
  return addr;
}

} // namespace espp
