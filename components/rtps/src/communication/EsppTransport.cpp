/*
The MIT License
Copyright (c) 2026 ATDev
Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:
The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.
THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE

This file is part of the espp embeddedRTPS port.
*/

#include "rtps/communication/EsppTransport.hpp"

#include "task.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <optional>
#include <vector>

#ifdef RTPS_ENABLE_FRAGMENTATION
#if defined(_WIN32)
#include <winsock2.h>
#else
#include <sys/socket.h>
#endif
#endif

using rtps::EsppTransport;

namespace {

bool parseIp4Address(const std::string &address, rtps::Ip4AddressBytes &out) {
  rtps::Ip4AddressBytes parsed{0, 0, 0, 0};
  const char *cursor = address.c_str();

  for (std::size_t i = 0; i < parsed.size(); ++i) {
    char *end = nullptr;
    const unsigned long value = std::strtoul(cursor, &end, 10);
    if (end == cursor || value > 255) {
      return false;
    }

    parsed[i] = static_cast<uint8_t>(value);
    if (i + 1 < parsed.size()) {
      if (*end != '.') {
        return false;
      }
      cursor = end + 1;
    } else if (*end != '\0') {
      return false;
    }
  }

  out = parsed;
  return true;
}

bool isMulticastAddress(const rtps::Ip4AddressBytes &addr) {
  return addr[0] >= 224 && addr[0] <= 239;
}

} // namespace

EsppTransport::EsppTransport(RxCallback callback, void *args)
    : EsppTransport(callback, args, TaskConfig{}) {}

EsppTransport::EsppTransport(RxCallback callback, void *args, const TaskConfig &tasks)
    : espp::BaseComponent("RtpsTransport", espp::Logger::Verbosity::WARN)
    , m_rxCallback(callback)
    , m_callbackArgs(args)
    , m_tasks(tasks) {
  espp::ThreadPool::Config pool_config;
  pool_config.worker_count =
      m_tasks.worker_count > 0 ? m_tasks.worker_count : TaskConfig{}.worker_count; // 0 = default
  // Bounded queue: rejected submissions are real backpressure signals (the
  // reactor re-arms the socket and the deferred dispatchers retry via their
  // timer), instead of an unbounded heap-backed backlog under overload.
  pool_config.max_queue_size = 64;
  pool_config.worker_task_config = m_tasks.worker_task;
  m_pool = std::make_shared<espp::ThreadPool>(pool_config);
  if (!m_pool->is_running()) {
    logger_.error("The receive workers ('{}') could not be started", m_tasks.worker_task.name);
  }

  espp::SocketReactor::Config reactor_config;
  reactor_config.thread_pool = m_pool;
  reactor_config.loop_task_config = m_tasks.reactor_task;
  reactor_config.log_level = espp::Logger::Verbosity::WARN;
  m_reactor = std::make_shared<espp::SocketReactor>(reactor_config);
  if (!m_reactor->is_running()) {
    logger_.error("The socket reactor ('{}') could not be started", m_tasks.reactor_task.name);
  }

  // The guaranteed-submission retry task, created now rather than on the
  // first rejection: a task created under load (the only time a rejection
  // happens) is the one whose creation fails, and on a build without
  // exceptions that failure ends the program. It sleeps until a job is parked.
  espp::Task::Config retry_config;
  retry_config.callback = [this](std::mutex &m, std::condition_variable &cv, bool &notified) {
    return retryLoop(m, cv, notified);
  };
  retry_config.task_config = m_tasks.retry_task;
  retry_config.log_level = espp::Logger::Verbosity::WARN;
  m_retryTask = espp::Task::make_unique(retry_config);
  m_retryTaskRunning = m_retryTask->start();
  if (!m_retryTaskRunning) {
    // Nothing can be guaranteed without it: a rejected submission is dropped
    // (with an error) instead of parked for a retry that would never come.
    logger_.error("Could not start the job-retry task '{}': a submission the worker pool "
                  "rejects will be dropped",
                  m_tasks.retry_task.name);
  }
}

EsppTransport::~EsppTransport() { stop(); }

bool EsppTransport::tasksRunning() const {
  return m_pool && m_pool->is_running() && m_reactor && m_reactor->is_running() &&
         m_retryTaskRunning;
}

bool EsppTransport::retryLoop(std::mutex &m, std::condition_variable &cv, bool &notified) {
  // Publish the task's synchronization objects for nudgeRetry() (once; the
  // values are stable for the task's lifetime).
  {
    std::lock_guard<std::mutex> nudge_lock(m_retryNudgeMutex);
    m_retryMutex = &m;
    m_retryCv = &cv;
  }
  bool saturated = false;
  {
    std::lock_guard<std::mutex> lock(m_pendingMutex);
    if (m_stopping) {
      return true; // stop() stops this task; nothing to resubmit
    }
    saturated = drainPendingLocked();
    m_pendingWork.store(!m_pendingByKey.empty());
  }
  // Sleep until a job is parked (m_pendingWork, set before the nudge) or
  // stop() notifies; while the pool is full, re-try every RETRY_PERIOD. The
  // Task's `notified` is left to the Task (its stop() sets it).
  std::unique_lock<std::mutex> lock(m);
  if (saturated) {
    cv.wait_for(lock, RETRY_PERIOD, [&notified] { return notified; });
  } else {
    cv.wait(lock, [&notified, this] { return notified || m_pendingWork.load(); });
  }
  return false; // stop() is observed through m_stopping at the top of the loop
}

void EsppTransport::nudgeRetry() {
  // Notify under the task's mutex: retryLoop() evaluates its wait predicate
  // (m_pendingWork, already set by the caller) under it, so the wake-up
  // cannot slip between the evaluation and the wait. The Task's `notified`
  // flag is left to Task::stop(): setting it here would need clearing, and a
  // stale one would turn the wait into a spin.
  std::lock_guard<std::mutex> nudge_lock(m_retryNudgeMutex);
  if (m_retryMutex != nullptr && m_retryCv != nullptr) {
    std::lock_guard<std::mutex> lock(*m_retryMutex);
    m_retryCv->notify_all();
  }
}

EsppTransport::Channel *EsppTransport::findChannel(Ip4Port_t port) {
  auto it = std::find_if(m_channels.begin(), m_channels.end(), [port](const auto &channel) {
    return channel.in_use && channel.port == port;
  });
  return (it != m_channels.end()) ? &(*it) : nullptr;
}

const EsppTransport::Channel *EsppTransport::findChannel(Ip4Port_t port) const {
  auto it = std::find_if(m_channels.begin(), m_channels.end(), [port](const auto &channel) {
    return channel.in_use && channel.port == port;
  });
  return (it != m_channels.end()) ? &(*it) : nullptr;
}

std::string EsppTransport::ip4ToString(const Ip4AddressBytes &addr) {
  return std::to_string(addr[0]) + "." + std::to_string(addr[1]) + "." + std::to_string(addr[2]) +
         "." + std::to_string(addr[3]);
}

bool EsppTransport::startReceiver(Channel &channel, Ip4Port_t receivePort,
                                  const ChannelOptions &options) {
  if (!channel.socket) {
    logger_.error("startReceiver called with null socket on port {}", receivePort);
    return false;
  }

  // Register the socket with the shared reactor instead of spawning a
  // dedicated blocking-recv task per port: add_udp_receiver() binds the socket
  // per the config and dispatches each datagram onto the reactor's worker
  // pool. One-shot arming guarantees at most one in-flight handler per socket,
  // preserving RTPS's per-locator ordering.
  espp::UdpSocket::ReceiveConfig receive_config;
  receive_config.port = receivePort;
  // Priority band for this channel's receive dispatch (metatraffic channels
  // run above user channels by default - see Domain) and optional DSCP marking
  // for traffic sent from this socket (dedicated endpoint ports).
  receive_config.band = options.band;
  receive_config.dscp = options.dscp;
  // The most of one datagram to read (Config::RECEIVE_BUFFER_SIZE): 65507 bytes
  // (the largest UDP payload) with fragmentation (a peer's DATA_FRAG datagrams), 8 KB without, and
  // on ESP-IDF 1472 by default when lwIP cannot reassemble IPv4 fragments (menuconfig RTPS ->
  // Receive buffer size). The reactor reads into pooled buffers of this size - one per receive
  // worker, sized at registration - so receiving does not allocate per datagram (issue #969). One
  // spare byte: a datagram that fills it was longer than RECEIVE_BUFFER_SIZE and arrived truncated,
  // so onReceive() drops it (and says so) rather than parse a cut-off message.
  receive_config.buffer_size = Config::RECEIVE_BUFFER_SIZE + 1;
  receive_config.on_receive_callback =
      [this, receivePort](std::vector<uint8_t> &data,
                          const espp::Socket::Info &sender) -> std::optional<std::vector<uint8_t>> {
    onReceive(receivePort, data, sender);
    return std::nullopt;
  };

  channel.reactor_id = m_reactor->add_udp_receiver(*channel.socket, receive_config);
  if (channel.reactor_id == espp::SocketReactor::INVALID_ID) {
    logger_.error("Failed to register UDP receiver on port {} with the reactor", receivePort);
    return false;
  }
  return true;
}

EsppTransport::Channel *EsppTransport::createChannel(Ip4Port_t receivePort, bool allow_reuse,
                                                     const ChannelOptions &options) {
  for (auto &channel : m_channels) {
    if (channel.in_use) {
      continue;
    }

    espp::UdpSocket::Config socket_config;
    socket_config.log_level = espp::Logger::Verbosity::WARN;
    channel.socket = std::make_unique<espp::UdpSocket>(socket_config);
    if (!channel.socket->is_valid()) {
      logger_.error("Failed to create valid UDP socket for port {}", receivePort);
      channel.socket.reset();
      return nullptr;
    }

#ifdef RTPS_ENABLE_FRAGMENTATION
    // Enlarge the kernel receive buffer so a burst of DATA_FRAG datagrams for one
    // large (fragmented) sample is not dropped before the reactor drains it.
    // Best-effort: some stacks clamp SO_RCVBUF, so failure is ignored. Only
    // compiled when fragmentation is enabled (never on the ESP32 default build).
    (void)channel.socket->set_receive_buffer_size(4 * 1024 *
                                                  1024); // request 4 MB (kernel may clamp)
#endif

    if (!allow_reuse && !channel.socket->disable_reuse()) {
      logger_.error("Failed to disable port reuse for unicast port {}", receivePort);
      channel.socket.reset();
      return nullptr;
    }

    channel.port = receivePort;
    channel.in_use = true;

    if (!startReceiver(channel, receivePort, options)) {
      channel.socket.reset();
      channel.port = 0;
      channel.in_use = false;
      return nullptr;
    }

    for (const auto &group : m_multicastGroups) {
      (void)channel.socket->add_multicast_group(group);
    }
    return &channel;
  }
  return nullptr;
}

void EsppTransport::onReceive(Ip4Port_t receivePort, std::vector<uint8_t> &data,
                              const espp::Socket::Info &sender) const {
  if (m_rxCallback == nullptr) {
    return;
  }
  if (data.size() > Config::RECEIVE_BUFFER_SIZE) {
    // Longer than the receive buffer: the datagram was truncated. Drop it, and
    // say so on the first one and every 100th after.
    const auto truncated = ++m_truncatedDatagrams;
    if (truncated == 1 || truncated % 100 == 0) {
      logger_.warn("Dropped {} datagram(s) longer than the {}-byte receive buffer (port {}); "
                   "raise RTPS_RECEIVE_BUFFER_SIZE (menuconfig RTPS -> Receive buffer size)",
                   truncated, Config::RECEIVE_BUFFER_SIZE, receivePort);
    }
    return;
  }

  Ip4AddressBytes remoteAddress{0, 0, 0, 0};
  if (!parseIp4Address(sender.address, remoteAddress)) {
    logger_.warn("Could not parse sender IPv4 address '{}', using 0.0.0.0", sender.address);
  }
  logger_.debug("received {} bytes on port {}", static_cast<unsigned int>(data.size()),
                receivePort);
  m_rxCallback(m_callbackArgs, data.data(), data.size(), receivePort,
               static_cast<Ip4Port_t>(sender.port), remoteAddress);
}

bool EsppTransport::submit(std::function<void()> job, espp::QosBand band) {
  if (!m_pool || !m_pool->try_submit(std::move(job), band)) {
    logger_.warn("Transport worker pool rejected a job (stopped or queue full)");
    return false;
  }
  return true;
}

void EsppTransport::submitGuaranteed(const void *key, std::function<void()> job,
                                     espp::QosBand band) {
  // try_submit only moves the job on the accept path; a rejected submit leaves
  // `job` intact, so it is safe to std::move here and still park it below.
  if (m_pool && m_pool->try_submit(std::move(job), band)) {
    return;
  }
  parkPendingJob(key, std::move(job), band, /*cap_to_one=*/false);
}
void EsppTransport::submitGuaranteedDrain(const void *key, std::function<void()> job,
                                          espp::QosBand band) {
  // Same accept path as submitGuaranteed(); on rejection park with the
  // pending-count capped at one (drain semantics - see the header).
  if (m_pool && m_pool->try_submit(std::move(job), band)) {
    return;
  }
  parkPendingJob(key, std::move(job), band, /*cap_to_one=*/true);
}

void EsppTransport::cancelGuaranteed(const void *key) {
  std::lock_guard<std::mutex> lock(m_pendingMutex);
  m_pendingByKey.erase(key);
}

void EsppTransport::parkPendingJob(const void *key, std::function<void()> job, espp::QosBand band,
                                   bool cap_to_one) {
  if (!parkPendingJobLocked(key, std::move(job), band, cap_to_one)) {
    return;
  }
  nudgeRetry();
}

bool EsppTransport::parkPendingJobLocked(const void *key, std::function<void()> job,
                                         espp::QosBand band, bool cap_to_one) {
  std::lock_guard<std::mutex> lock(m_pendingMutex);
  if (m_stopping) {
    return false; // teardown: nothing to guarantee anymore
  }
  if (!m_retryTaskRunning) {
    logger_.error("Worker pool rejected a job and the job-retry task is not running: dropped");
    return false;
  }
  // Coalesce by producer: a repeated poke for the same writer just bumps its
  // owed count (the job/band are identical), so the map is bounded by the
  // producer count and nothing is ever dropped. Each owed run re-invokes
  // progress() once, preserving one-poke/one-sample.
  auto &entry = m_pendingByKey[key];
  entry.job = std::move(job);
  entry.band = band;
  if (cap_to_one) {
    // Drain semantics (submitGuaranteedDrain): the job re-arms itself while
    // unsent data remains, so one pending run per producer suffices; counting
    // per poke would accumulate debt for samples a KEEP_LAST history has
    // already overwritten.
    entry.count = 1;
  } else {
    ++entry.count;
  }
  // Wake the retry task (it may already be awake: a nudge is idempotent).
  // The flag is set under m_pendingMutex, the nudge is sent after releasing
  // it (nudgeRetry takes the task's mutex, which the task holds while it
  // evaluates its wait predicate).
  m_pendingWork.store(true);
  return true;
}

bool EsppTransport::drainPendingLocked() {
  // Fair drain: submit at most one owed run per key per pass and rotate
  // the starting key across passes, with NO band ordering at this
  // admission stage. Draining one key to exhaustion starved later keys;
  // sorting by band here was no better - a continuously-owed higher-band
  // producer would take the only freed slot on every pass and starve
  // lower bands forever, violating submitGuaranteed()'s eventual-run
  // contract. Round-robin admission guarantees every key is admitted
  // within N passes of a free slot; PRIORITY is preserved because each job
  // is submitted at its own band and the pool's banded queues (with
  // aging) decide execution order among admitted jobs.
  bool saturated = false;
  using MapIt = std::map<const void *, PendingProgress>::iterator;
  std::vector<MapIt> ready;
  ready.reserve(m_pendingByKey.size());
  for (auto it = m_pendingByKey.begin(); it != m_pendingByKey.end(); ++it) {
    if (it->second.count > 0) {
      ready.push_back(it);
    }
  }
  if (!ready.empty()) {
    // Rotate the start so a different key leads each tick.
    std::rotate(ready.begin(), ready.begin() + (m_drainRotor++ % ready.size()), ready.end());
    while (!saturated) {
      bool submitted_this_pass = false;
      for (MapIt it : ready) {
        if (it->second.count == 0) {
          continue;
        }
        // Pass a COPY of the job - it is reused `count` times, so it must
        // not be moved out (try_submit takes it by rvalue).
        if (!m_pool ||
            !m_pool->try_submit(std::function<void()>(it->second.job), it->second.band)) {
          saturated = true; // pool full; remaining owed runs retry after RETRY_PERIOD
          break;
        }
        --it->second.count;
        submitted_this_pass = true;
      }
      if (!submitted_this_pass) {
        break; // every key drained (or nothing left to submit)
      }
    }
    // Drop fully-drained keys.
    for (auto it = m_pendingByKey.begin(); it != m_pendingByKey.end();) {
      if (it->second.count == 0) {
        it = m_pendingByKey.erase(it);
      } else {
        ++it;
      }
    }
  }
  return saturated;
}

void EsppTransport::stop() {
  // Quiesce the guaranteed-job retry FIRST: cancel is synchronous, so no
  // retry callback runs during or after the reactor/pool teardown below, and
  // parked jobs (which may reference writers) are dropped before endpoint
  // teardown.
  {
    std::lock_guard<std::mutex> lock(m_pendingMutex);
    m_stopping = true;
    m_pendingByKey.clear();
  }
  if (m_retryTask) {
    nudgeRetry(); // wake the loop so it observes m_stopping
    m_retryTask->stop();
    std::lock_guard<std::mutex> nudge_lock(m_retryNudgeMutex);
    m_retryMutex = nullptr;
    m_retryCv = nullptr;
  }
  if (m_reactor) {
    m_reactor->stop();
  }
  if (m_pool) {
    m_pool->stop();
  }
  // Backstop: retired sockets are normally destroyed promptly by the
  // reactor's removal-completion callback; anything still parked here (e.g.
  // a completion that never fired because the pool died first) is safe to
  // close now that the reactor and pool have quiesced.
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  m_retiredSockets.clear();
}

bool EsppTransport::ensureReceivePort(Ip4Port_t receivePort, bool is_multicast,
                                      const ChannelOptions &options) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);

  Channel *existing = findChannel(receivePort);
  if (existing != nullptr) {
    return true;
  }

  Channel *created = createChannel(receivePort, /*allow_reuse=*/is_multicast, options);
  return created != nullptr;
}

bool EsppTransport::releaseReceivePort(Ip4Port_t receivePort) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  Channel *channel = findChannel(receivePort);
  if (channel == nullptr) {
    return false;
  }
  // RETIRE the socket instead of destroying it here: an in-flight (or
  // just-submitted) reactor dispatch still references it, and destroying it
  // now is a use-after-free - a handler was observed blocking forever on the
  // freed object's internal logger mutex, which then wedged
  // SocketReactor::stop()'s in-flight wait (the CI shutdown hang). The
  // reactor's removal-completion callback destroys the retired socket -
  // closing the fd and unbinding the port - as soon as the registration is
  // fully gone and no handler can reference it (usually immediately; at the
  // latest when the in-flight handler finishes). stop() remains the backstop
  // for any socket whose completion never fired (e.g. the pool died first).
  // The socket must be parked BEFORE remove(): the completion callback can
  // run synchronously on this thread.
  espp::UdpSocket *retired = channel->socket.get();
  m_retiredSockets.push_back(std::move(channel->socket));
  const espp::SocketReactor::Id reactor_id = channel->reactor_id;
  channel->reactor_id = espp::SocketReactor::INVALID_ID;
  channel->port = 0;
  channel->in_use = false;
  if (reactor_id != espp::SocketReactor::INVALID_ID) {
    // Non-blocking: never wait here - the in-flight handler may need locks
    // this caller's stack holds (Domain/transport mutexes).
    m_reactor->remove(reactor_id, [this, retired]() { destroyRetiredSocket(retired); });
  } else {
    // Never registered on the reactor: nothing can reference it.
    destroyRetiredSocket(retired);
  }
  return true;
}

void EsppTransport::destroyRetiredSocket(espp::UdpSocket *socket) {
  // Removal-completion path: may run on the releasing caller's own thread
  // (recursive m_mutex makes that safe), a reactor pool worker, or the
  // reactor loop. Erasing under m_mutex closes the fd and unbinds the port;
  // racing stop() (which clears the whole retired list) simply makes this a
  // no-op - the pointer is only used to FIND the entry, never dereferenced.
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  const auto it = std::find_if(
      m_retiredSockets.begin(), m_retiredSockets.end(),
      [socket](const std::unique_ptr<espp::UdpSocket> &s) { return s.get() == socket; });
  if (it != m_retiredSockets.end()) {
    m_retiredSockets.erase(it);
  }
}

std::size_t EsppTransport::retiredSocketCount() const {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);
  return m_retiredSockets.size();
}

bool EsppTransport::joinMultiCastGroup(const Ip4AddressBytes &addr) const {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);

  const std::string group = ip4ToString(addr);
  const bool already_joined =
      std::any_of(m_multicastGroups.begin(), m_multicastGroups.end(),
                  [&](const auto &existing_group) { return existing_group == group; });
  if (already_joined) {
    return true;
  }

  bool any_joined = false;
  bool has_active_channels = false;
  for (auto &channel : m_channels) {
    if (!channel.in_use || !channel.socket) {
      continue;
    }
    has_active_channels = true;
    any_joined = channel.socket->add_multicast_group(group) || any_joined;
  }

  if (!has_active_channels) {
    // No active sockets yet: defer join until channels are created.
    m_multicastGroups.push_back(group);
    return true;
  }

  if (any_joined) {
    m_multicastGroups.push_back(group);
    return true;
  }

  logger_.warn("Failed to join multicast group {} on all active channels", group);
  return false;
}

void EsppTransport::sendPacket(PacketInfo &info) {
  std::lock_guard<std::recursive_mutex> lock(m_mutex);

  Channel *channel = findChannel(info.srcPort);
  if (channel == nullptr) {
    // Sending from one of our own unicast ports: apply unicast semantics
    // (no port sharing) if the channel was not already registered.
    channel = createChannel(info.srcPort, /*allow_reuse=*/false, ChannelOptions{});
  }

  if (channel == nullptr || !channel->socket) {
    logger_.error("No UDP channel available for source port {}", info.srcPort);
    return;
  }

  if (info.payload.empty()) {
    return;
  }

  espp::UdpSocket::SendConfig send_config;
  const Ip4AddressBytes destination = info.destAddr;
  send_config.ip_address = ip4ToString(destination);
  send_config.port = info.destPort;
  send_config.is_multicast_endpoint = isMulticastAddress(info.destAddr);

  (void)channel->socket->send(info.payload, send_config);
}
