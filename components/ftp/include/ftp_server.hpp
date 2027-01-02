#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#include <esp_random.h>
#else
#include <random>
#endif

#include "base_component.hpp"
#include "task.hpp"
#include "tcp_socket.hpp"

#include "ftp_client_session.hpp"

namespace espp {
/// \brief A class that implements a FTP server.
class FtpServer : public BaseComponent {
public:
  /// \brief A class that implements a FTP server.
  /// \note The IP Address is not currently used to select the right
  ///       interface, but is instead passed to the FtpClientSession so that
  ///       it can be used in the PASV command.
  /// \param ip_address The IP address to listen on.
  /// \param port The port to listen on.
  /// \param root The root directory of the FTP server.
  FtpServer(std::string_view ip_address, uint16_t port, const std::filesystem::path &root)
      : BaseComponent("FtpServer")
      , ip_address_(ip_address)
      , port_(port)
      , server_({.log_level = Logger::Verbosity::WARN})
      , root_(root) {}

  /// \brief Destroy the FTP server.
  ~FtpServer() { stop(); }

  /// \brief Start the FTP server.
  /// Bind to the port and start accepting connections.
  /// \return True if the server was started, false otherwise.
  bool start() {
    if (accept_task_ && accept_task_->is_started()) {
      logger_.error("Server was already started");
      return false;
    }

    if (!server_.is_valid()) {
      server_.reinit(); // after stop()
    }

    if (!server_.bind(port_)) {
      logger_.error("Failed to bind to port {}", port_);
      return false;
    }

    int max_pending_connections = 5;
    if (!server_.listen(max_pending_connections)) {
      logger_.error("Failed to listen on port {}", port_);
      return false;
    }

    FtpClientSession::prepare(server_);

    using namespace std::placeholders;
    accept_task_ = std::make_unique<Task>(Task::Config{
        .callback = std::bind(&FtpServer::accept_task_function, this, _1, _2, _3),
        .task_config =
            {
                .name = "FtpServer::accept_task",
                .stack_size_bytes = 1024 * 6,
            },
        .log_level = Logger::Verbosity::WARN,
    });
    accept_task_->start();
    return true;
  }

  /// \brief Stop the FTP server.
  void stop() {
    stop_accepting();
    clear_clients();
    server_.close();
  }

protected:
  /// \brief Stop accepting new connections.
  void stop_accepting() {
    if (accept_task_ && accept_task_->is_started()) {
      accept_task_->stop();
    }
  }

  void clear_clients() {
    std::lock_guard<std::mutex> lk(clients_mutex_);
    clients_.clear();
  }

  /// \brief The number of clients that can be connected at the same time.
  /// \details On a chip there are only a few sockets. A client needs two, and one more
  ///     while it transfers something in the passive mode, and the server needs one.
#if defined(CONFIG_LWIP_MAX_SOCKETS)
  static constexpr size_t MAX_CLIENTS =
      std::clamp<size_t>((std::max(CONFIG_LWIP_MAX_SOCKETS, 4) - 2) / 2, 1, 10);
#else
  static constexpr size_t MAX_CLIENTS = 10;
#endif

  /// \brief Check if there can be another client.
  bool has_room_for_client() {
    size_t num_clients = 0;
    {
      std::lock_guard<std::mutex> lk(clients_mutex_);
      num_clients = clients_.size();
    }
    if (num_clients >= MAX_CLIENTS) {
      return false;
    }
#if defined(ESP_PLATFORM)
    // The program ends if the task of the session, or something that it does, gets no
    // memory. So there has to be enough for commands of all clients at the same time: most
    // need up to 5 KB each, RMD 10 KB, and a download up to 16 KB, with the cache of FAT for
    // the file and the data that is on its way
    static constexpr size_t SESSION_MEMORY = FtpClientSession::STACK_SIZE + 1024 * 2;
    static constexpr size_t COMMAND_MEMORY = 1024 * 16;
    return heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) >=
               SESSION_MEMORY &&
           heap_caps_get_free_size(MALLOC_CAP_DEFAULT) >=
               SESSION_MEMORY + COMMAND_MEMORY * (num_clients + 1);
#else
    return true;
#endif
  }

  /// \brief Remove the clients that have disconnected.
  void remove_disconnected_clients() {
    std::lock_guard<std::mutex> lk(clients_mutex_);
    for (auto it = clients_.begin(); it != clients_.end();) {
      if (!it->second->is_connected() || !it->second->is_alive()) {
        logger_.info("Client {} disconnected, removing", it->first);
        it = clients_.erase(it);
      } else {
        ++it;
      }
    }
  }

  bool accept_task_function(std::mutex &m, std::condition_variable &cv, bool &task_notified) {
    // now, and not only when the next client comes, as they still have memory
    remove_disconnected_clients();
    // wait only for a while, so that this task can be stopped
    if (!FtpClientSession::wait_readable(server_)) {
      return false;
    }
    // A client may have left just now, maybe to come back with this connection. Its session
    // needs a moment to see that. (The new connection waits without a socket until accept().
    // On a chip another client may need the last one for its data)
    remove_disconnected_clients();
    for (int i = 0; i < 10 && !has_room_for_client(); i++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      remove_disconnected_clients();
    }
    auto client_ptr = server_.accept();
    if (!client_ptr) {
      logger_.error("Could not accept connection");
      // if we failed to accept that means there are no connections available
      // so we should delay a little bit
      using namespace std::chrono_literals;
      std::unique_lock<std::mutex> lk(m);
      cv.wait_for(lk, 1ms, [&task_notified] { return task_notified; });
      task_notified = false;
      // don't want to stop the task
      return false;
    }

    if (!has_room_for_client()) {
      logger_.warn("Too many clients, or not enough memory for another one");
      FtpClientSession::prepare(*client_ptr);
      static constexpr std::string_view RESPONSE = "421 Too many connections, try again later.\r\n";
      ::send(client_ptr->native_handle(), RESPONSE.data(), static_cast<int>(RESPONSE.size()),
             FtpClientSession::SEND_FLAGS);
      return false;
    }

    // we have a new client, so make a new client id
    int client_id = generate_client_id();

    logger_.info("Accepted connection from {}, id {}", client_ptr->get_remote_info(), client_id);

    // create a new client session
    auto client_session_ptr =
        std::make_unique<FtpClientSession>(client_id, ip_address_, std::move(client_ptr), root_);

    // add the client session to the map of clients
    std::lock_guard<std::mutex> lk(clients_mutex_);
    // add the new client
    clients_[client_id] = std::move(client_session_ptr);

    // don't want to stop the task
    return false;
  }

  int generate_client_id() {
#if defined(ESP_PLATFORM)
    return esp_random();
#else
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dis(0, std::numeric_limits<int>::max());
    return dis(gen);
#endif
  }

  void remove_client_task(int client_id) {
    std::lock_guard<std::mutex> lk(clients_mutex_);
    clients_.erase(client_id);
  }

  std::string ip_address_;
  uint16_t port_;
  TcpSocket server_;
  std::unique_ptr<Task> accept_task_;

  std::filesystem::path root_;

  std::mutex clients_mutex_;
  std::unordered_map<int, std::unique_ptr<FtpClientSession>> clients_;
};
} // namespace espp
