#include "udp_socket.hpp"

#include <array>
#include <mutex>
#include <thread>

#if !defined(_WIN32) && !defined(ESP_PLATFORM)
#include <poll.h>
#endif

using namespace espp;

namespace {
// Wait up to `timeout` for `fd` to become readable: > 0 readable (or in error,
// which the following receive reports), 0 timed out, < 0 the wait failed.
// poll() on POSIX hosts, where a valid descriptor may be >= FD_SETSIZE and
// FD_SET would write outside its fd_set; select() on Windows (an fd_set holds
// socket handles, not bits) and on ESP-IDF (lwIP descriptors are always below
// its FD_SETSIZE).
int wait_readable(sock_type_t fd, std::chrono::milliseconds timeout) {
#if defined(_WIN32) || defined(ESP_PLATFORM)
  fd_set readfds;
  FD_ZERO(&readfds);
  FD_SET(fd, &readfds);
  struct timeval tv;
  tv.tv_sec = static_cast<long>(timeout.count() / 1000);
  tv.tv_usec = static_cast<long>((timeout.count() % 1000) * 1000);
  return ::select(static_cast<int>(fd) + 1, &readfds, nullptr, nullptr, &tv);
#else
  struct pollfd pfd {};
  pfd.fd = fd;
  pfd.events = POLLIN;
  return ::poll(&pfd, 1, static_cast<int>(timeout.count()));
#endif
}

#ifdef _WIN32
int last_socket_error() { return WSAGetLastError(); }
#else
int last_socket_error() { return errno; }
#endif
#if !defined(ESP_PLATFORM)
#ifdef _WIN32
void set_last_socket_error(int err) { WSASetLastError(err); }
#else
void set_last_socket_error(int err) { errno = err; }
#endif
#endif

bool is_transient_send_error(int err) {
#ifdef _WIN32
  return err == WSAEWOULDBLOCK || err == WSAENOBUFS;
#else
  return err == EAGAIN || err == EWOULDBLOCK || err == ENOBUFS || err == ENOMEM;
#endif
}

constexpr int transient_send_retry_count = 5;
constexpr auto transient_send_retry_delay = std::chrono::milliseconds(2);

int transient_send_retry_limit(int err) {
#if defined(ESP_PLATFORM)
  if (err == ENOBUFS || err == ENOMEM) {
    return 0;
  }
#endif
  return transient_send_retry_count;
}

int send_to(sock_type_t fd, std::span<const uint8_t> data, const struct sockaddr_in &address) {
  return static_cast<int>(::sendto(fd, reinterpret_cast<const char *>(data.data()), data.size(), 0,
                                   reinterpret_cast<const struct sockaddr *>(&address),
                                   sizeof(address)));
}

#if defined(ESP_PLATFORM)
int send_datagram(sock_type_t fd, std::span<const uint8_t> data,
                  const struct sockaddr_in &address) {
  return send_to(fd, data, address);
}
#else
bool has_port(sock_type_t fd) {
  struct sockaddr_in address {};
  socklen_t size = sizeof(address);
  return ::getsockname(fd, reinterpret_cast<struct sockaddr *>(&address), &size) == 0 &&
         address.sin_port != 0;
}

#if defined(_WIN32)
constexpr std::array reuse_options{SO_REUSEADDR};
#else
constexpr std::array reuse_options{SO_REUSEADDR, SO_REUSEPORT};
#endif

// The system chooses the port of a socket that was not bound when it sends for the first time.
// With address reuse, which is on for every socket, that can be a port that another socket has
// as well, which would get the responses then. So reuse is off for that one call. (lwIP only
// chooses ports that are free.)
int send_datagram(sock_type_t fd, std::span<const uint8_t> data,
                  const struct sockaddr_in &address) {
  if (has_port(fd)) {
    return send_to(fd, data, address);
  }
  // one at a time: another thread may be sending with this socket for the first time, too.
  // (Never destroyed: the destructor of a static object may send)
  static std::mutex &mutex = *new std::mutex;
  std::lock_guard<std::mutex> lock(mutex);
  if (has_port(fd)) {
    return send_to(fd, data, address);
  }
  std::array<int, reuse_options.size()> before{};
  for (size_t i = 0; i < before.size(); i++) {
    socklen_t size = sizeof(before[i]);
    ::getsockopt(fd, SOL_SOCKET, reuse_options[i], reinterpret_cast<char *>(&before[i]), &size);
    const int off = 0;
    ::setsockopt(fd, SOL_SOCKET, reuse_options[i], reinterpret_cast<const char *>(&off),
                 sizeof(off));
  }
  const int num_bytes_sent = send_to(fd, data, address);
  const int err = last_socket_error();
  if (num_bytes_sent < 0 && !has_port(fd)) {
    // it can still be bound to a port that others have
    for (size_t i = 0; i < before.size(); i++) {
      const int on = before[i] != 0;
      ::setsockopt(fd, SOL_SOCKET, reuse_options[i], reinterpret_cast<const char *>(&on),
                   sizeof(on));
    }
  }
  set_last_socket_error(err); // for the caller
  return num_bytes_sent;
}
#endif
} // namespace

UdpSocket::UdpSocket(const UdpSocket::Config &config)
    : Socket(Type::DGRAM, Logger::Config{.tag = "UdpSocket", .level = config.log_level}) {}

UdpSocket::~UdpSocket() { stop_receiving(); }

void UdpSocket::stop_receiving() {
  // Stop the receive task first - it waits for data in bounded select() slices
  // (see server_task_function), so this returns promptly - and only then close
  // the socket. Closing a descriptor another thread is blocked on to wake it is
  // a race (the number can be reused by the next socket opened), which
  // ThreadSanitizer reports.
  if (task_ && task_->is_started()) {
    task_->stop();
  }
  cleanup();
}

bool UdpSocket::send(const std::vector<uint8_t> &data, const UdpSocket::SendConfig &send_config) {
  return send(std::span<const uint8_t>{data.data(), data.size()}, send_config);
}

bool UdpSocket::send(std::string_view data, const UdpSocket::SendConfig &send_config) {
  return send(std::span<const uint8_t>{reinterpret_cast<const uint8_t *>(data.data()), data.size()},
              send_config);
}

bool UdpSocket::send(std::span<const uint8_t> data, const UdpSocket::SendConfig &send_config) {
  if (!is_valid()) {
    logger_.error("Socket invalid, cannot send");
    return false;
  }
  if (send_config.is_multicast_endpoint) {
    // configure it for multicast (pinning the egress interface if one was provided)
    if (!make_multicast(1, true, send_config.multicast_interface)) {
      logger_.error("Cannot make multicast: {}", error_string());
      return false;
    }
  }
  if (send_config.wait_for_response) {
    // set the receive timeout
    if (!set_receive_timeout(send_config.response_timeout)) {
      logger_.error("Could not set receive timeout to {}: {}", send_config.response_timeout.count(),
                    error_string());
      return false;
    }
  }
  // sendto
  Socket::Info server_info;
  server_info.init_ipv4(send_config.ip_address, send_config.port);
  auto server_address = server_info.ipv4_ptr();
  logger_.info("Client sending {} bytes to {}:{}", data.size(), send_config.ip_address,
               send_config.port);
  int num_bytes_sent = -1;
  for (int attempt = 0; attempt <= transient_send_retry_count; attempt++) {
    num_bytes_sent = send_datagram(socket_, data, *server_address);
    if (num_bytes_sent >= 0) {
      break;
    }
    int err = last_socket_error();
    int retry_limit = transient_send_retry_limit(err);
    if (!is_transient_send_error(err)) {
      logger_.error("Error occurred during sending {} bytes to {}:{}: {}", data.size(),
                    send_config.ip_address, send_config.port, error_string(err));
      return false;
    }
    if (attempt >= retry_limit) {
#if defined(ESP_PLATFORM)
      if (err == ENOBUFS || err == ENOMEM) {
        logger_.warn("Dropping UDP send of {} bytes to {}:{} due to TX backpressure: {}",
                     data.size(), send_config.ip_address, send_config.port, error_string(err));
        return false;
      }
#endif
      logger_.error("Error occurred during sending {} bytes to {}:{}: {}", data.size(),
                    send_config.ip_address, send_config.port, error_string(err));
      return false;
    }
    logger_.warn("Transient send failure sending {} bytes to {}:{} (attempt {}/{}): {}",
                 data.size(), send_config.ip_address, send_config.port, attempt + 1,
                 retry_limit + 1, error_string(err));
    std::this_thread::sleep_for(transient_send_retry_delay);
  }
  if (num_bytes_sent < 0) {
    return false;
  }
  logger_.debug("Client sent {} bytes", num_bytes_sent);
  // we don't need to wait for a response and the socket is good;
  if (!send_config.wait_for_response) {
    return true;
  }
  if (send_config.response_size == 0) {
    logger_.warn("Response requested, but response_size=0, not waiting for response!");
    // NOTE: we did send successfully, so we return true and warn about
    // misconfiguration
    return true;
  }
  std::vector<uint8_t> received_data;
  logger_.info("Client waiting for response");
  if (!receive(send_config.response_size, received_data, server_info)) {
    logger_.warn("Client could not get response");
    return false;
  }
  logger_.info("Client got {} bytes of response", received_data.size());
  if (send_config.on_response_callback) {
    logger_.debug("Client calling response callback");
    send_config.on_response_callback(received_data);
  }
  return true;
}

bool UdpSocket::receive(size_t max_num_bytes, std::vector<uint8_t> &data,
                        Socket::Info &remote_info) {
  if (!is_valid()) {
    logger_.error("Socket invalid, cannot receive.");
    return false;
  }
  // recvfrom
  auto remote_address = remote_info.ipv4_ptr();
  socklen_t socklen = sizeof(*remote_address);
  // Receive straight into the caller's vector, then shrink it to what arrived:
  // no separate buffer and no copy. A vector reused across calls keeps its
  // capacity, so from the second call on this allocates nothing (issue #969:
  // a per-datagram allocation fails on a fragmented embedded heap, and with
  // exceptions off a failed `new` aborts).
  data.resize(max_num_bytes);
  logger_.debug("Receiving up to {} bytes", max_num_bytes);
  int num_bytes_received =
      recvfrom(socket_.load(std::memory_order_relaxed), reinterpret_cast<char *>(data.data()),
               static_cast<int>(max_num_bytes), 0,
               reinterpret_cast<struct sockaddr *>(remote_address), &socklen);
  // if we didn't receive anything return false and don't do anything else
  if (num_bytes_received < 0) {
    data.clear();
    if (logger_.get_verbosity() <= espp::Logger::Verbosity::DEBUG) {
      logger_.debug("Receive failed: {}", error_string());
    }
    return false;
  }
  data.resize(static_cast<size_t>(num_bytes_received));
  remote_info.update();
  logger_.debug("Received {} bytes from {}", num_bytes_received, remote_info);
  return true;
}

bool UdpSocket::bind(const UdpSocket::ReceiveConfig &receive_config) {
  if (!is_valid()) {
    logger_.error("Socket invalid, cannot bind.");
    return false;
  }
  // configure the server socket accordingly - assume IPV4 and bind to the
  // any address "0.0.0.0"
  struct sockaddr_in server_addr {};
  server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  server_addr.sin_family = address_family_;
  server_addr.sin_port = htons(receive_config.port);
  int err = ::bind(socket_, reinterpret_cast<struct sockaddr *>(&server_addr), sizeof(server_addr));
  if (err < 0) {
    logger_.error("Unable to bind: {}", error_string());
    return false;
  }
  if (receive_config.is_multicast_endpoint) {
    // enable multicast (pinning the egress interface if one was provided)
    if (!make_multicast(1, true, receive_config.multicast_interface)) {
      logger_.error("Unable to make bound socket multicast: {}", error_string());
      return false;
    }
    // add multicast group, joining on the requested interface (if any)
    if (!add_multicast_group(receive_config.multicast_group, receive_config.multicast_interface)) {
      logger_.error("Unable to add multicast group to bound socket: {}", error_string());
      return false;
    }
  }
  return true;
}

bool UdpSocket::start_receiving(Task::BaseConfig &task_config,
                                const UdpSocket::ReceiveConfig &receive_config) {
  if (task_ && task_->is_started()) {
    logger_.error("Server is already receiving");
    return false;
  }
  if (!is_valid()) {
    logger_.error("Socket invalid, cannot start receiving.");
    return false;
  }
  server_receive_callback_ = receive_config.on_receive_callback;
  if (!bind(receive_config)) {
    return false;
  }
  // the task receives every datagram into this buffer: size it once, now
  server_receive_data_.reserve(receive_config.buffer_size);
  // The task waits (bounded) for data before receiving; bound the receive too,
  // for a readiness reported spuriously (e.g. a datagram that fails its
  // checksum and is discarded in between), so the task - and stop_receiving(),
  // which stops it before closing the socket - always make progress. Without
  // the bound that is not guaranteed, so refuse to start (as SocketReactor
  // refuses such a registration).
  if (!set_receive_timeout(std::chrono::seconds(1))) {
    logger_.error("Could not set a receive timeout on port {}; not starting the receive task "
                  "(an unbounded blocking receive could hang stop_receiving())",
                  receive_config.port);
    return false;
  }
  // set the callback function
  using namespace std::placeholders;
  // start the thread
  task_ = Task::make_unique({
      .callback =
          std::bind(&UdpSocket::server_task_function, this, receive_config.buffer_size, _1, _2, _3),
      .task_config = task_config,
  });
  task_->start();
  return true;
}

bool UdpSocket::server_task_function(size_t buffer_size, std::mutex &m, std::condition_variable &cv,
                                     bool &task_notified) {
  // Wait (bounded) for a datagram, so the task never blocks indefinitely in
  // recvfrom and stop_receiving() can stop it before closing the socket.
  using namespace std::chrono_literals;
  if (wait_readable(socket_.load(std::memory_order_relaxed), 100ms) == 0) {
    return false; // nothing yet: give the task a chance to stop
  }
  // receive data, into buffers the task reuses for every datagram
  auto &received_data = server_receive_data_;
  auto &sender_info = server_sender_info_;
  if (!receive(buffer_size, received_data, sender_info)) {
    // if we failed to receive, then likely we should delay a little bit
    std::unique_lock<std::mutex> lk(m);
    auto stop_requested = cv.wait_for(lk, 1ms, [&task_notified] { return task_notified; });
    task_notified = false;
    if (stop_requested) {
      return true;
    }
    return false;
  }
  if (!server_receive_callback_) {
    logger_.error("Server receive callback is invalid");
    return false;
  }
  // callback
  auto maybe_response = server_receive_callback_(received_data, sender_info);
  // send if callback returned data
  if (!maybe_response.has_value()) {
    return false;
  }
  const auto &response = maybe_response.value();
  // sendto
  logger_.info("Server responding to {} with message of length {}", sender_info, response.size());
  auto sender_address = sender_info.ipv4_ptr();
  int num_bytes_sent =
      sendto(socket_, reinterpret_cast<const char *>(response.data()), response.size(), 0,
             reinterpret_cast<struct sockaddr *>(sender_address), sizeof(*sender_address));
  if (num_bytes_sent < 0) {
    logger_.error("Error occurred responding: {}", error_string());
  }
  logger_.info("Server responded with {} bytes", num_bytes_sent);
  // don't want to stop the task
  return false;
}
