#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include <sys/types.h>
#if !defined(_WIN32)
#include <cerrno>
#include <fcntl.h>
#include <sys/poll.h>
#include <sys/select.h>
#endif

#if defined(ESP_PLATFORM)
#include "esp_random.h"
#else
#include <random>
#endif

#include "base_component.hpp"
#include "file_system.hpp"
#include "task.hpp"
#include "tcp_socket.hpp"

namespace espp {
/// Class representing a client that is connected to the FTP server. This
/// class is used by the FtpServer class to handle the client's requests.
class FtpClientSession : public BaseComponent {
public:
  explicit FtpClientSession(int id, std::string_view local_address,
                            std::unique_ptr<espp::TcpSocket> socket,
                            const std::filesystem::path &root_path)
      : BaseComponent("FtpClientSession " + std::to_string(id))
      , id_(id)
      , local_ip_address_(local_address)
      , root_path_(absolute(root_path))
      , current_directory_(root_path_)
      , socket_(std::move(socket))
      , passive_socket_({.log_level = Logger::Verbosity::WARN}) {
    logger_.debug("Client session {} created", id_);
    prepare(*socket_);
    passive_socket_.close(); // until PASV: there are only a few sockets on a chip
    send_welcome_message();
    using namespace std::placeholders;
    task_ = std::make_unique<Task>(Task::Config{
        .callback = std::bind(&FtpClientSession::task_function, this, _1, _2, _3),
        .task_config =
            {
                .name = "FtpClientSession",
                .stack_size_bytes = STACK_SIZE,
            },
        .log_level = Logger::Verbosity::WARN,
    });
    task_->start();
  }

  ~FtpClientSession() {
    logger_.debug("Client session {} destroyed", id_);
    task_->stop();
  }

  /// \brief Get the id of the client session.
  /// \return The id of the client session.
  int id() const { return id_; }

  /// \brief Get the current directory of the client session.
  /// \return The current directory of the client session.
  std::filesystem::path current_directory() const { return current_directory_; }

  /// \brief Check if the client session has a valid control connection.
  /// \details This function checks if the client session has a valid control
  ///     connection. A control connection is valid if the control socket is
  ///     valid and connected.
  /// \return True if the control connection is valid, false otherwise.
  bool is_connected() const { return socket_ && socket_->is_connected(); }

  /// \brief Check if the client is using a passive data connection.
  /// \details This function checks if the client is using a passive data
  ///     connection. A client is using a passive data connection if the
  ///     client has sent a PASV command and the session was able to create
  ///     a passive socket.
  /// \return True if the client is using a passive data connection, false
  ///     otherwise.
  bool is_passive_data_connection() const { return is_passive_data_connection_; }

  /// \brief Check if the client session is alive.
  /// \details This function checks if the client session is alive. A client
  ///     session is alive if the task is running.
  /// \return True if the client session is alive, false otherwise.
  bool is_alive() const { return task_ && task_->is_started(); }

  /// \brief Flags for send(): a client that is gone is an error, and not a signal that
  ///     ends the program. See also prepare().
#if defined(MSG_NOSIGNAL)
  static constexpr int SEND_FLAGS = MSG_NOSIGNAL;
#else
  static constexpr int SEND_FLAGS = 0;
#endif

  /// \brief The stack of the task of a session.
  static constexpr size_t STACK_SIZE = 1024 * 8;

  /// \brief Wait until there is something to read from a socket, or a connection to
  ///     accept.
  /// \details It does not wait for long, so that a task that calls it again and
  ///     again can be stopped.
  /// \param socket The socket.
  /// \return True if there is, also if the connection was closed. False if not.
  static bool wait_readable(const Socket &socket) { return wait(socket, Wait::RECEIVE); }

  /// \brief Prepare a socket for the use with wait_readable(): no call for it blocks.
  /// \param socket The socket.
  static void prepare(const Socket &socket) {
    const auto handle = socket.native_handle();
#if defined(_WIN32)
    u_long enable = 1;
    ioctlsocket(handle, FIONBIO, &enable);
#else
    const int flags = fcntl(handle, F_GETFL, 0);
    fcntl(handle, F_SETFL, (flags < 0 ? 0 : flags) | O_NONBLOCK);
#if defined(SO_NOSIGPIPE)
    // a client that is gone is an error, and not a signal that ends the program
    const int enable = 1;
    setsockopt(handle, SOL_SOCKET, SO_NOSIGPIPE, &enable, sizeof(enable));
#endif
#endif
  }

protected:
  /// \brief How long to wait for a client that does not connect, or sends nothing
  ///     more, on a data connection.
  static constexpr std::chrono::seconds DATA_TIMEOUT{30};

  /// \brief The longest path that a client can use, and how many directories can be in
  ///     each other in it. A std::filesystem::path needs memory for each of them.
#if defined(ESP_PLATFORM)
  static constexpr size_t MAX_PATH_LENGTH = 255;
  static constexpr size_t MAX_PATH_LEVELS = 32;
#else
  static constexpr size_t MAX_PATH_LENGTH = 4096;
  static constexpr size_t MAX_PATH_LEVELS = 1000;
#endif

  /// \brief What to wait for.
  enum class Wait {
    RECEIVE, ///< Something to receive, or a connection to accept
    SEND,    ///< Room for something to send
    CONNECT, ///< The end of connect()
  };

  /// \brief Wait for a while until a call for a socket can do something.
  /// \param socket The socket.
  /// \param what What to wait for.
  /// \return True if it can, also if that is an error.
  static bool wait(const Socket &socket, Wait what) {
    const auto handle = socket.native_handle();
#if !defined(_WIN32)
    if (handle < 0 || handle >= FD_SETSIZE) {
      // select() cannot take it. (With a negative one this only waits)
      pollfd waiting{};
      waiting.fd = handle;
      waiting.events = what == Wait::RECEIVE ? POLLIN : POLLOUT;
      return poll(&waiting, 1, 100) > 0;
    }
#endif
    fd_set handles, errors;
    FD_ZERO(&handles);
    FD_SET(handle, &handles);
    FD_ZERO(&errors);
    FD_SET(handle, &errors);
    timeval timeout{};
    timeout.tv_usec = 100 * 1000;
    // (Windows has a connection that failed in the errors. For the others that set has
    // urgent data, which nobody receives here)
    const int count =
        select(static_cast<int>(handle) + 1, what == Wait::RECEIVE ? &handles : nullptr,
               what == Wait::RECEIVE ? nullptr : &handles,
               what == Wait::CONNECT ? &errors : nullptr, &timeout);
    if (count < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return count > 0;
  }

  /// \brief Check if the last call for a socket failed only because it would have had
  ///     to wait.
  static bool would_block() {
#if defined(_WIN32)
    return WSAGetLastError() == WSAEWOULDBLOCK;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS || errno == EINTR;
#endif
  }

  /// \brief Wait until a call for a socket can do something, as long as the session is
  ///     not stopped, and for DATA_TIMEOUT at the most.
  /// \param socket The socket.
  /// \param what What to wait for.
  /// \return True if it can.
  bool wait_long(const Socket &socket, Wait what) const {
    const auto end = std::chrono::steady_clock::now() + DATA_TIMEOUT;
    while (!wait(socket, what)) {
      if (!is_alive() || std::chrono::steady_clock::now() > end) {
        return false;
      }
    }
    return true;
  }

  /// \brief Send all data.
  /// \param socket The socket.
  /// \param data The data.
  /// \return True if all of it was sent. False if not, for example because the client
  ///     does not take it, or the session is stopped.
  bool send_all(const Socket &socket, std::string_view data) const {
    while (!data.empty()) {
      const size_t size = std::min<size_t>(data.size(), 16 * 1024);
      const auto sent =
          ::send(socket.native_handle(), data.data(), static_cast<int>(size), SEND_FLAGS);
      if (sent > 0) {
        data.remove_prefix(static_cast<size_t>(sent));
      } else if (!would_block() || !wait_long(socket, Wait::SEND)) {
        return false;
      }
    }
    return true;
  }

  /// \brief Receive what there is, without waiting.
  /// \param socket The socket.
  /// \param buffer Where to put it.
  /// \return The number of bytes, or 0 if the client has closed the connection, or -1
  ///     after an error, or std::nullopt if there is nothing now.
  static std::optional<int> receive_now(const Socket &socket, std::vector<uint8_t> &buffer) {
    const auto received = ::recv(socket.native_handle(), reinterpret_cast<char *>(buffer.data()),
                                 static_cast<int>(buffer.size()), 0);
    if (received < 0 && would_block()) {
      return std::nullopt;
    }
    return received < 0 ? -1 : static_cast<int>(received);
  }

  /// \brief Check if a path is a directory or something in it. Both are normalized.
  static bool is_within(const std::filesystem::path &path, const std::filesystem::path &directory) {
    const auto [end, next] =
        std::mismatch(directory.begin(), directory.end(), path.begin(), path.end());
    return end == directory.end();
  }

  /// \brief Get a path in a form in which two names that are the same for a file system
  ///     are equal. FAT ignores the case, and dots and spaces at the end.
  static std::filesystem::path simplify(const std::filesystem::path &path) {
    std::filesystem::path simple;
    for (const auto &part : path) {
      std::string name = part.string();
      const auto end = name.find_last_not_of(". ");
      if (end != std::string::npos) {
        name.resize(end + 1);
      }
      std::transform(name.begin(), name.end(), name.begin(), [](char letter) {
        return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a') : letter;
      });
      simple /= name;
    }
    return simple;
  }

  /// \brief Resolve each `.` and `..` in a path, and remove a slash at its end.
  static std::filesystem::path normalize(const std::filesystem::path &path) {
    auto normal = path.lexically_normal();
    return normal.has_filename() || !normal.has_relative_path() ? normal : normal.parent_path();
  }

  /// \brief Get a path as an absolute and normalized one.
  static std::filesystem::path absolute(const std::filesystem::path &path) {
    std::error_code ec;
    const auto full = path.is_absolute() ? path : std::filesystem::absolute(path, ec);
    return normalize(ec ? path : full);
  }

  /// \brief Function which handles requests from the client.
  /// \details This function is called by the task to handle requests from
  ///     the client. This function is called in a loop until it returns
  ///     true, which indicates that the task should stop.
  /// \param m The mutex to use for waiting on the condition variable.
  /// \param cv The condition variable to use for waiting.
  /// \param task_notified A flag to indicate if the task was notified.
  /// \return True if the task should stop, false otherwise.
  bool task_function(std::mutex &m, std::condition_variable &cv, bool &task_notified) {
    {
      // delay here
      using namespace std::chrono_literals;
      std::unique_lock<std::mutex> lk(m);
      cv.wait_for(lk, 1ms, [&task_notified] { return task_notified; });
      task_notified = false;
    }

    if (!socket_ || !socket_->is_connected()) {
      logger_.info("Not connected any more, stopping the task");
      close_connections();
      // stop the task
      return true;
    }

    // wait for the client, but only for a while, so that the task can be stopped
    if (!wait_readable(*socket_)) {
      return false;
    }

    static constexpr size_t max_request_size = 1024;
    std::vector<uint8_t> request_data(max_request_size);
    const auto received = receive_now(*socket_, request_data);
    if (!received) {
      return false;
    }
    if (*received <= 0) {
      // the client has closed the connection, or it is broken. In the second case
      // there is an error each time from now on
      logger_.info("The client is gone, stopping the task");
      close_connections();
      // stop the task
      return true;
    }
    logger_.info("Received {} bytes", *received);

    // there can be several commands, or a part of one
    requests_.append(reinterpret_cast<const char *>(request_data.data()),
                     static_cast<size_t>(*received));
    size_t end = 0;
    while (socket_->is_connected() && is_alive() &&
           (end = requests_.find('\n')) != std::string::npos) {
      std::string request = requests_.substr(0, end);
      requests_.erase(0, end + 1);
      if (request.empty() || request.back() != '\r') {
        request += '\r';
      }
      request += '\n';
      if (!handle_request_safely(request)) {
        logger_.error("Failed to handle request");
      }
    }
    if (requests_.size() > max_request_size) {
      requests_.clear();
      send_response(500, "Syntax error, command line too long.");
    }

    // don't want to stop the task
    return false;
  }

  /// \brief Handle a request, and tell the client if there was an exception.
  /// \details No function that is used here should throw one. But if one does, for
  ///     example as there is no memory, it must not end the program. This is only
  ///     possible if exceptions are enabled, which they are not by default in ESP-IDF.
  /// \param request The request to handle.
  /// \return True if the request was handled, false otherwise.
  bool handle_request_safely(std::string_view request) {
#if defined(__cpp_exceptions)
    try {
      return handle_request(request);
    } catch (const std::exception &error) {
      logger_.error("Failed to handle request: {}", error.what());
      data_socket_.reset();
      send_response(451, "Requested action aborted: error in processing.");
      return false;
    }
#else
    return handle_request(request);
#endif
  }

  /// \brief Close all connections of this client.
  void close_connections() {
    data_socket_.reset();
    passive_socket_.close();
    if (socket_) {
      socket_->close(); // (and no more: another task may be in is_connected())
    }
  }

  /// \brief Send a response to the client.
  /// \details This function sends a response to the client. This function
  ///     uses the control socket and not the data socket.
  /// \param status_code The status code of the response.
  /// \param message The message of the response.
  /// \param multiline Whether or not the response is multiline.
  /// \return True if the response was sent successfully, false otherwise.
  bool send_response(int status_code, std::string_view message, bool multiline = false) {
    std::string response =
        std::to_string(status_code) + (multiline ? "-" : " ") + std::string{message} + "\r\n";
    if (!send_all(*socket_, response)) {
      logger_.error("Failed to send response");
      return false;
    }
    return true;
  }

  /// \brief Get the path that an argument of a command means.
  /// \details The argument is relative to the current directory, or absolute. In
  ///     the result each `.` and `..` is resolved.
  /// \param argument The argument of the command.
  /// \return The path, or std::nullopt if it is not in the root directory, or too long.
  std::optional<std::filesystem::path> resolve_path(std::string_view argument) const {
#if defined(_WIN32)
    if (argument.size() > MAX_PATH_LENGTH) {
      return std::nullopt;
    }
    auto path = normalize(current_directory_ / std::filesystem::path{argument});
    if (path.native().size() > MAX_PATH_LENGTH ||
        static_cast<size_t>(std::distance(path.begin(), path.end())) > MAX_PATH_LEVELS) {
      return std::nullopt;
    }
#else
    // This is done with the text, as a std::filesystem::path needs much more memory: it also
    // stores each part of itself
    std::string text;
    size_t levels = 0;
    const auto append = [&](std::string_view names) {
      while (!names.empty()) {
        const auto end = std::min(names.find('/'), names.size());
        const auto name = names.substr(0, end);
        names.remove_prefix(std::min(end + 1, names.size()));
        if (name == "..") {
          if (levels > 0) {
            text.resize(text.rfind('/'));
            levels--;
          }
        } else if (!name.empty() && name != ".") {
          text += '/';
          text += name;
          levels++;
        }
      }
    };
    if (argument.empty() || argument.front() != '/') {
      append(current_directory_.native());
    }
    append(argument);
    if (text.size() > MAX_PATH_LENGTH || levels > MAX_PATH_LEVELS) {
      return std::nullopt;
    }
    std::filesystem::path path(text.empty() ? "/" : text);
#endif
    if (!is_within(path, root_path_)) {
      return std::nullopt;
    }
    return path;
  }

  /// \brief Get the path in the arguments of a command, or tell the client
  ///     what is wrong with it.
  /// \param arguments The arguments of the command, with the end of the line.
  /// \param path The path, see resolve_path().
  /// \return True if there is a path. If not, the response was sent.
  bool get_path(std::string_view arguments, std::filesystem::path &path) {
    auto path_end = arguments.find("\r\n");
    if (path_end == std::string_view::npos) {
      logger_.error("Failed to parse path");
      send_response(501, "Syntax error in parameters or arguments.");
      return false;
    }
    if (arguments.substr(0, path_end).find('\0') != std::string_view::npos) {
      // the file system would only see what is before it, which may be another path
      logger_.error("Path with a zero");
      send_response(501, "Syntax error in parameters or arguments.");
      return false;
    }
#if defined(ESP_PLATFORM)
    if (arguments.substr(0, path_end).find('\\') != std::string_view::npos) {
      // it separates directories on FAT, as '/' does, so the checks would not see them
      logger_.error("Path with a backslash");
      send_response(550, "File name not allowed.");
      return false;
    }
#endif
    const auto resolved = resolve_path(arguments.substr(0, path_end));
    if (!resolved) {
      logger_.warn("Not in the root directory, or too long: {}", arguments.substr(0, path_end));
      send_response(550, "Not in the root directory of the server, or too long.");
      return false;
    }
    path = *resolved;
    return true;
  }

  /// \brief Check if the client has said how to connect for data.
  /// \return True if so. If not, the response was sent.
  bool check_data_connection() {
    if (is_passive_data_connection_ || data_socket_) {
      return true;
    }
    send_response(425, "Use PORT or PASV first.");
    return false;
  }

  /// \brief Connect to the client for data, or wait until it has connected,
  ///     depending on the mode.
  /// \return True if data_socket_ is connected.
  bool open_data_connection() {
    if (is_passive_data_connection_) {
      if (!passive_socket_.is_valid()) {
        logger_.error("Passive socket is invalid");
        return false;
      }
      // accept the connection
      data_socket_.reset();
      if (wait_long(passive_socket_, Wait::RECEIVE)) {
        data_socket_ = passive_socket_.accept();
      }
      if (!data_socket_ || !data_socket_->is_valid()) {
        logger_.error("The client did not connect");
        data_socket_.reset();
        return false;
      }
      prepare(*data_socket_);
      return true;
    }
    // connect to the client
    if (!connect_to_client()) {
      logger_.error("Failed to connect to client");
      data_socket_.reset();
      return false;
    }
    return true;
  }

  /// \brief Connect data_socket_ to the address of the last PORT command.
  /// \return True if it is connected.
  bool connect_to_client() {
    if (!data_socket_ || !data_socket_->is_valid()) {
      return false;
    }
    prepare(*data_socket_);
    Socket::Info client;
    client.init_ipv4(data_ip_address_, data_port_);
    const auto handle = data_socket_->native_handle();
    if (::connect(handle, reinterpret_cast<const sockaddr *>(client.ipv4_ptr()),
                  sizeof(sockaddr_in)) == 0) {
      return true;
    }
    if (!would_block() || !wait_long(*data_socket_, Wait::CONNECT)) {
      return false;
    }
    int error = 0;
    socklen_t size = sizeof(error);
    return getsockopt(handle, SOL_SOCKET, SO_ERROR, reinterpret_cast<char *>(&error), &size) == 0 &&
           error == 0;
  }

  /// \brief Receive the next data from the data connection.
  /// \param buffer Where to put it.
  /// \return The number of bytes, or 0 at the end, which is when the client closes the
  ///     connection, or -1 after an error, if nothing came for too long, or if the
  ///     session is stopped.
  int receive_block(std::vector<uint8_t> &buffer) const {
    while (is_alive() && wait_long(*data_socket_, Wait::RECEIVE)) {
      if (const auto received = receive_now(*data_socket_, buffer)) {
        return *received;
      }
    }
    logger_.error("No data from the client");
    return -1;
  }

  /// \brief Receive data from the client.
  /// \return The data received from the client, or std::nullopt if
  ///         receiving the data failed.
  std::optional<std::vector<uint8_t>> receive_data() {
    if (!open_data_connection()) {
      return {};
    }
    // receive the data
    std::vector<uint8_t> data;
    std::vector<uint8_t> buffer(1024);
    int received = 0;
    while ((received = receive_block(buffer)) > 0) {
      data.insert(data.end(), buffer.begin(), buffer.begin() + received);
    }
    data_socket_.reset();
    if (received < 0) {
      return {};
    }
    return data;
  }

  /// \brief Send data to the client.
  /// \details This function sends data to the client. This function uses the
  ///     data socket and not the control socket, and handles both active and
  ///     passive mode.
  /// \param data The data to send.
  /// \return True if the data was sent successfully, false otherwise.
  bool send_data(std::string_view data) {
    if (!open_data_connection()) {
      return false;
    }
    // send the data
    bool success = send_all(*data_socket_, data);
    // close the data socket
    data_socket_.reset();
    return success;
  }

  /// \brief Receive a file from the client.
  /// \details This function receives a file from the client. This function
  ///     uses the data socket and not the control socket, and handles both
  ///     active and passive mode.
  /// \note This function has to be used instead of receive_data() because
  ///     receive_data() needs the whole data in memory, which is not possible
  ///     for large files.
  /// \param file_path The path to the file to store the data in.
  /// \return True if the file was received successfully, false otherwise.
  bool receive_file(std::filesystem::path &file_path) {
    if (!open_data_connection()) {
      return false;
    }
    // open the file
    std::ofstream file(file_path, std::ios::binary);
    if (!file.is_open()) {
      logger_.error("Failed to open file");
      data_socket_.reset();
      return false;
    }

    auto start = std::chrono::high_resolution_clock::now();
    size_t total_size = 0;
    // receive the data
    std::vector<uint8_t> buffer(1024);
    int received = 0;
    while (file.good() && (received = receive_block(buffer)) > 0) {
      total_size += static_cast<size_t>(received);
      // write it to the file
      logger_.debug("Writing {} bytes", received);
      file.write(reinterpret_cast<char *>(buffer.data()), received);
    }
    auto end = std::chrono::high_resolution_clock::now();
    float elapsed = std::chrono::duration<float>(end - start).count();
    logger_.info("Received {} bytes in {:.2f} seconds ({:.2f} bytes/s)", total_size, elapsed,
                 total_size / elapsed);
    file.close();
    data_socket_.reset();
    if (!file.good()) {
      logger_.error("Failed to write the file, the file system may be full");
      return false;
    }
    // the client closes the connection at the end of the file
    return received == 0;
  }

  /// \brief Send a file to the client.
  /// \details This function sends a file to the client. This function uses
  ///     the data socket and not the control socket, and handles both active
  ///     and passive mode.
  /// \note This function has to be used instead of send_data() because
  ///     send_data() needs the whole data in memory, which is not possible
  ///     for large files.
  /// \param file_path The path to the file to send.
  /// \return True if the file was sent successfully, false otherwise.
  bool send_file(std::filesystem::path &file_path) {
    if (!open_data_connection()) {
      return false;
    }

    // open the file
    std::ifstream file(file_path, std::ios::in | std::ios::binary);
    if (!file.is_open()) {
      logger_.error("Failed to open file");
      data_socket_.reset();
      return false;
    }
    // get the file size
    file.seekg(0, std::ios::end);
    std::size_t file_size = file.tellg();
    logger_.debug("File size: {}", file_size);
    file.seekg(0, std::ios::beg);
    // send the file
    auto start = std::chrono::high_resolution_clock::now();
    size_t total_size = 0;
    static constexpr std::size_t buffer_size = 1024;
    std::unique_ptr<char[]> buffer(new char[buffer_size]);
    while (true) {
      file.read(buffer.get(), buffer_size);
      std::size_t bytes_read = file.gcount();
      if (bytes_read == 0) {
        break;
      }
      std::string_view data(buffer.get(), bytes_read);
      if (!is_alive() || !send_all(*data_socket_, data)) {
        logger_.error("Failed to send file");
        data_socket_.reset();
        return false;
      }
      total_size += bytes_read;
    }
    file.close();
    auto end = std::chrono::high_resolution_clock::now();
    float elapsed = std::chrono::duration<float>(end - start).count();
    logger_.info("Sent {} bytes in {:.2f} seconds ({:.2f} bytes/s)", total_size, elapsed,
                 total_size / elapsed);

    // close the data socket
    data_socket_.reset();
    return true;
  }

  bool parse_ftp_command(std::string_view request, std::string_view &command,
                         std::string_view &arguments) const {
    // parses the command from the FTP client's request. The command is the
    // first word in the request. The command is case insensitive.
    // The command is followed by a space and then the arguments.
    // The arguments are separated by spaces.
    // The command and arguments are all ASCII strings.
    if (request.empty()) {
      return false;
    }
    auto command_end = request.find(' ');
    // if there is a space, then there are arguments
    if (command_end != std::string_view::npos) {
      // the command is the first word
      command = request.substr(0, command_end);
      // the arguments are the rest of the request
      arguments = request.substr(command_end + 1);
      return true;
    }
    // if there is no space, then there are no arguments
    // no arguments, strip the \r\n from the end
    auto request_end = request.find("\r\n");
    if (request_end == std::string_view::npos) {
      return false;
    }
    // the command is the first word
    command = request.substr(0, request_end);
    // there are no arguments
    arguments = "";
    return true;
  }

  /// \brief Handle a request.
  /// \param request The request to handle.
  /// \return True if the request was handled, false otherwise.
  bool handle_request(std::string_view request) {
    logger_.info("Handling request: {}", request);
    std::string_view command;
    std::string_view arguments;
    if (!parse_ftp_command(request, command, arguments)) {
      logger_.error("Failed to parse FTP command");
      return false;
    }
    // commands are case insensitive
    std::string upper_case(command);
    std::transform(upper_case.begin(), upper_case.end(), upper_case.begin(), [](char letter) {
      return letter >= 'a' && letter <= 'z' ? static_cast<char>(letter - 'a' + 'A') : letter;
    });
    command = upper_case;
    if (command == "USER") {
      return handle_user(arguments);
    }
    if (command == "PASS") {
      return handle_pass(arguments);
    }
    if (command == "SYST") {
      return handle_syst(arguments);
    }
    if (command == "FEAT") {
      return handle_feat(arguments);
    }
    if (command == "PWD") {
      return handle_pwd(arguments);
    }
    if (command == "CWD") {
      return handle_cwd(arguments);
    }
    if (command == "CDUP") {
      return handle_cdup(arguments);
    }
    if (command == "TYPE") {
      return handle_type(arguments);
    }
    if (command == "PASV") {
      return handle_pasv(arguments);
    }
    if (command == "PORT") {
      return handle_port(arguments);
    }
    if (command == "LIST") {
      return handle_list(arguments);
    }
    if (command == "SIZE") {
      return handle_size(arguments);
    }
    if (command == "RETR") {
      return handle_retr(arguments);
    }
    if (command == "STOR") {
      return handle_stor(arguments);
    }
    if (command == "DELE") {
      return handle_dele(arguments);
    }
    if (command == "MKD") {
      return handle_mkd(arguments);
    }
    if (command == "RMD") {
      return handle_rmd(arguments);
    }
    if (command == "RNFR") {
      return handle_rnfr(arguments);
    }
    if (command == "RNTO") {
      return handle_rnto(arguments);
    }
    if (command == "NOOP") {
      return handle_noop(arguments);
    }
    if (command == "QUIT") {
      return handle_quit(arguments);
    }
    return handle_unknown(request);
  }

  /// \brief Send a welcome message to the client.
  /// \details This function sends a welcome message to the client.
  /// \return True if the welcome message was sent successfully, false
  bool send_welcome_message() { return send_response(220, "Welcome to espp FTP server"); }

  /// \brief Handle the USER command.
  /// The USER command is used to specify the user name (USER is a
  /// synonym for the USER NAME command). The argument field is a
  /// Telnet string identifying the user.
  /// \param arguments The arguments to the USER command.
  /// \return True if the command was handled, false otherwise.
  bool handle_user(std::string_view arguments) {
    logger_.info("Handling user: {}", arguments);
    // parse the username
    auto username_end = arguments.find("\r\n");
    if (username_end == std::string_view::npos) {
      logger_.error("Failed to parse username");
      return false;
    }
    username_ = arguments.substr(0, username_end);
    logger_.info("Username: {}", username_);
    return send_response(331, "User name okay, need password.");
  }

  /// \brief Handle the PASS command.
  /// The PASS command is used to specify the user's password. The
  /// argument field is a Telnet string specifying the user's
  /// password. This command must be immediately preceded by the
  /// user name command, and, for some sites, completes the user's
  /// identification for access control.
  /// \param arguments The arguments to the PASS command.
  /// \return True if the command was handled, false otherwise.
  bool handle_pass(std::string_view arguments) {
    logger_.info("Handling pass: {}", arguments);
    // parse the password
    auto password_end = arguments.find("\r\n");
    if (password_end == std::string_view::npos) {
      logger_.error("Failed to parse password");
      return false;
    }
    password_ = arguments.substr(0, password_end);

    /*
    // TODO: check the username and password
    if (username_ == "anonymous" && password_ == "anonymous") {
      return send_response(230, "User logged in, proceed.");
    } else {
      return send_response(530, "Incorrect credentials.");
    }
    */

    return send_response(230, "User logged in, proceed.");
  }

  /// \brief Handle the SYST command.
  /// \details The SYST command prints the system type.
  /// \param arguments The arguments to the SYST command.
  /// \return True if the command was handled, false otherwise.
  bool handle_syst(std::string_view arguments) {
    logger_.info("Handling syst: {}", arguments);
    // TODO: print the system type
    return send_response(215, "UNIX Type: L8");
  }

  /// \brief Handle the FEAT command.
  /// \details The FEAT command lists the features supported by the server.
  /// \param arguments The arguments to the FEAT command.
  /// \return True if the command was handled, false otherwise.
  bool handle_feat(std::string_view arguments) {
    logger_.info("Handling feat: {}", arguments);
    // format the message containing the features
    std::string message = "Features:\r\n";
    message += " USER\r\n";
    message += " PASS\r\n";
    message += " SYST\r\n";
    message += " FEAT\r\n";
    message += " PWD\r\n";
    message += " CWD\r\n";
    message += " CDUP\r\n";
    message += " TYPE\r\n";
    message += " PASV\r\n";
    message += " PORT\r\n";
    message += " LIST\r\n";
    message += " SIZE\r\n";
    message += " RETR\r\n";
    message += " STOR\r\n";
    message += " DELE\r\n";
    message += " MKD\r\n";
    message += " RMD\r\n";
    message += " RNFR\r\n";
    message += " RNTO\r\n";
    message += " NOOP\r\n";
    message += " QUIT\r\n";
    bool success = send_response(211, message, true);
    return success && send_response(211, "End");
  }

  /// \brief Handle the PWD command.
  /// \details The PWD command prints the current directory.
  /// \param arguments The arguments to the PWD command.
  /// \return True if the command was handled, false otherwise.
  bool handle_pwd(std::string_view arguments) {
    logger_.info("Handling pwd: {}", arguments);
    // make the message containing the current directory
    std::string message =
        std::string{"\""} + current_directory_.string() + "\" is the current directory";
    return send_response(257, message);
  }

  /// \brief Handle the CWD command.
  /// \details The CWD command changes the current directory. It cannot leave the root
  ///     directory of the server.
  /// \param arguments The arguments to the CWD command.
  /// \return True if the command was handled, false otherwise.
  bool handle_cwd(std::string_view arguments) {
    logger_.info("Handling cwd: {}", arguments);
    return change_directory(arguments);
  }

  /// \brief Change the current directory, and tell the client.
  /// \param arguments The directory, with the end of the line.
  /// \return True if the response was sent successfully, false otherwise.
  bool change_directory(std::string_view arguments) {
    std::filesystem::path new_directory;
    if (!get_path(arguments, new_directory)) {
      return true;
    }
    std::error_code ec;
    if (!std::filesystem::exists(new_directory, ec)) {
      return send_response(550, "Directory does not exist.");
    }
    if (!std::filesystem::is_directory(new_directory, ec)) {
      return send_response(550, "Not a directory.");
    }
    current_directory_ = new_directory;
    logger_.debug("Current directory: {}", current_directory_.string());
    return send_response(250, "Directory successfully changed.");
  }

  /// \brief Handle the CDUP command.
  /// \details The CDUP command changes the current directory to the parent
  ///     directory.
  /// \param arguments The arguments to the CDUP command.
  /// \return True if the command was handled, false otherwise.
  bool handle_cdup(std::string_view arguments) {
    logger_.info("Handling cdup: {}", arguments);
    return change_directory("..\r\n");
  }

  /// \brief Handle the TYPE command.
  /// \details The TYPE command specifies the representation type as described
  ///     in the Section on Data Representation and Storage. Several types
  ///     take a second parameter. The first parameter is denoted by a single
  ///     Telnet character, as is the second Format parameter for ASCII and
  ///     EBCDIC; the second parameter for local byte is a decimal integer to
  ///     indicate Bytesize. The parameters are separated by a \<SP\> (Space,
  ///     ASCII code 32).
  /// \param arguments The arguments to the TYPE command.
  /// \return True if the command was handled, false otherwise.
  bool handle_type(std::string_view arguments) {
    logger_.info("Handling type: {}", arguments);
    // parse the type
    auto type_end = arguments.find("\r\n");
    if (type_end == std::string_view::npos) {
      logger_.error("Failed to parse type");
      return false;
    }
    std::string_view type = arguments.substr(0, type_end);
    // handle the ASCII (A) type
    if (type == "A") {
      return send_response(200, "Switching to ASCII mode.");
    }
    // handle the binary (I) type
    if (type == "I") {
      return send_response(200, "Switching to Binary mode.");
    }
    // handle the EBCDIC (E) type
    if (type == "E") {
      return send_response(200, "Switching to EBCDIC mode.");
    }
    return send_response(504, "Command not implemented for that parameter.");
  }

  /// \brief Handle the PASV command.
  /// \details The PASV command requests the server to "listen" on a data
  ///     port (which is not its default data port) and to wait for a
  ///     connection rather than initiate one upon receipt of a transfer
  ///     command. The response to this command includes the host and port
  ///     address this server is listening on.
  /// \param arguments The arguments to the PASV command.
  /// \return True if the command was handled, false otherwise.
  bool handle_pasv(std::string_view arguments) {
    logger_.info("Handling pasv: {}", arguments);
#if defined(ESP_PLATFORM)
    int port = esp_random() % 10000 + 1024;
#else
    int port = static_cast<int>(std::random_device{}() % 10000) + 1024;
#endif
    // randomly select a port number
    logger_.debug("Selected port: {}", port);
    // ensure that the socket is closed and ready to be used again
    passive_socket_.reinit();
    // ensure the data connection is closed
    data_socket_.reset();
    is_passive_data_connection_ = false;
    // create the data connection socket and listen on it
    if (!passive_socket_.bind(port)) {
      logger_.error("Failed to bind data socket");
      return send_response(425, "Failed to create data connection.");
    }
    int max_pending_connections = 1;
    if (!passive_socket_.listen(max_pending_connections)) {
      logger_.error("Failed to listen on data socket");
      return send_response(425, "Failed to create data connection.");
    }
    prepare(passive_socket_);
    // replace the periods with commas
    std::string ip_address = local_ip_address_;
    std::replace(ip_address.begin(), ip_address.end(), '.', ',');
    // format the response message with the address and port
    auto message =
        fmt::format("Entering Passive Mode ({},{},{})", ip_address, port / 256, port % 256);
    logger_.debug("Response message: {}", message);
    // set the data connection mode to passive
    is_passive_data_connection_ = true;
    // send the response
    return send_response(227, message);
  }

  /// \brief Handle the PORT command.
  /// \details The PORT command is used to specify the address and port to
  ///     which the server should connect for the next data transfer.
  /// \param arguments The arguments to the PORT command.
  /// \return True if the command was handled, false otherwise.
  bool handle_port(std::string_view arguments) {
    logger_.info("Handling port: {}", arguments);
    // six numbers: four of the address, two of the port
    std::array<unsigned, 6> numbers{};
    const char *next = arguments.data();
    const char *const arguments_end = next + arguments.size();
    for (size_t i = 0; i < numbers.size(); i++) {
      const auto [end, error] = std::from_chars(next, arguments_end, numbers[i]);
      const char separator = i + 1 < numbers.size() ? ',' : '\r';
      if (error != std::errc{} || numbers[i] > 255 || end == arguments_end || *end != separator) {
        logger_.error("Failed to parse port");
        return send_response(501, "Syntax error in parameters or arguments.");
      }
      next = end + 1;
    }
    data_ip_address_ = fmt::format("{}.{}.{}.{}", numbers[0], numbers[1], numbers[2], numbers[3]);
    data_port_ = static_cast<uint16_t>(numbers[4] * 256 + numbers[5]);
    logger_.info("IP address: {}", data_ip_address_);
    logger_.info("Port: {}", data_port_);
    // create the data socket and connect to it
    data_socket_.reset();
    data_socket_ =
        std::make_unique<TcpSocket>(TcpSocket::Config{.log_level = Logger::Verbosity::WARN});
    is_passive_data_connection_ = false;
    return send_response(200, "PORT command successful.");
  }

  /// @brief Handle the LIST command
  /// The LIST command lists the contents of the current directory.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_list(std::string_view arguments) {
    logger_.info("Handling list: {}", arguments);
    std::error_code ec;
    // (SPIFFS has no directories, and does not know the one of the mount point)
    if (current_directory_ != root_path_ &&
        !std::filesystem::is_directory(current_directory_, ec)) {
      return send_response(550, "Directory does not exist.");
    }
    if (!check_data_connection()) {
      return true;
    }
    if (!send_response(150, "File status okay; about to open data connection.")) {
      logger_.error("Failed to send response");
      return false;
    }

    // send the entries as they come, as all of them may not fit into memory
    bool success = open_data_connection();
    if (success) {
      std::string block;
      const auto send_block = [&]() {
        const bool sent = is_alive() && send_all(*data_socket_, block);
        block.clear();
        return sent;
      };
      const espp::FileSystem::ListConfig config{};
      success = espp::FileSystem::get().list_directory(current_directory_.string(), config,
                                                       [&](const std::string &entry) {
                                                         block += entry;
                                                         return block.size() < 1024 || send_block();
                                                       }) &&
                send_block();
      data_socket_.reset();
    }
    if (!success) {
      logger_.error("Failed to send directory listing");
      return send_response(426, "Connection closed; transfer aborted.");
    }
    return send_response(226, "Closing data connection. Requested file action successful.");
  }

  /// @brief Handle the SIZE command
  /// The SIZE command returns the size of a file.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_size(std::string_view arguments) {
    logger_.info("Handling size: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    std::error_code ec;
    if (!std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File does not exist.");
    }
    if (!std::filesystem::is_regular_file(full_path, ec)) {
      return send_response(550, "Not a regular file.");
    }
    // get the size of the file
    auto size = std::filesystem::file_size(full_path, ec);
    if (ec) {
      logger_.error("Failed to get file size: {}", ec.message());
      return send_response(550, "Failed to get file size.");
    }
    // send the response
    return send_response(213, std::to_string(size));
  }

  /// @brief Handle the RETR command
  /// The RETR command retrieves a file from the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_retr(std::string_view arguments) {
    logger_.info("Handling retr: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    std::error_code ec;
    if (!std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File does not exist.");
    }
    if (!std::filesystem::is_regular_file(full_path, ec)) {
      return send_response(550, "Not a regular file.");
    }
    if (!check_data_connection()) {
      return true;
    }
    if (!send_response(150, "File status okay; about to open data connection.")) {
      logger_.error("Failed to send response");
      return false;
    }
    // send the file over the data connection
    if (!send_file(full_path)) {
      logger_.error("Failed to send file");
      return send_response(426, "Connection closed; transfer aborted.");
    }
    return send_response(226, "Closing data connection. Requested file action successful.");
  }

  /// @brief Handle the STOR command
  /// The STOR command stores a file on the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_stor(std::string_view arguments) {
    logger_.info("Handling stor: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    // NOTE: we don't check if the file exists, because we want to overwrite it
    if (!check_data_connection()) {
      return true;
    }
    if (!send_response(150, "File status okay; about to open data connection.")) {
      logger_.error("Failed to send response");
      return false;
    }
    // receive the file over the data connection
    if (!receive_file(full_path)) {
      logger_.error("Failed to receive file");
      return send_response(426, "Connection closed; transfer aborted.");
    }
    // and send the response
    return send_response(226, "Closing data connection. Requested file action successful.");
  }

  /// @brief Handle the QUIT command
  /// The QUIT command closes the connection.
  /// @note After sending the response, the control connection is closed and the
  ///       control connection socket is cleaned up. Any further commands will
  ///       not be handled and the client will have to reconnect.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_quit(std::string_view arguments) {
    logger_.info("Handling quit: {}", arguments);
    bool success = send_response(221, "Service closing control connection.");
    // close the control connection
    socket_->close();
    return success;
  }

  /// @brief Handle the DELE command
  /// The DELE command deletes a file on the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_dele(std::string_view arguments) {
    logger_.info("Handling dele: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    std::error_code ec;
    if (!std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File does not exist.");
    }
    if (!std::filesystem::is_regular_file(full_path, ec)) {
      return send_response(550, "Not a regular file.");
    }
    espp::FileSystem::get().remove(full_path, ec);
    if (ec) {
      logger_.error("Failed to delete file: {}", ec.message());
      return send_response(550, fmt::format("Failed to delete file: {}", ec.message()));
    }
    return send_response(250, "Requested file action okay, completed.");
  }

  /// @brief Handle the RMD command
  /// The RMD command removes a directory on the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_rmd(std::string_view arguments) {
    logger_.info("Handling rmd: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    if (full_path == root_path_) {
      return send_response(550, "The root directory cannot be removed.");
    }
    std::error_code ec;
    if (!std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File does not exist.");
    }
    if (!std::filesystem::is_directory(full_path, ec)) {
      return send_response(550, "Not a directory.");
    }
    espp::FileSystem::get().remove(full_path, ec);
    if (ec) {
      logger_.error("Failed to delete directory: {}", ec.message());
      return send_response(550, fmt::format("Failed to delete directory: {}", ec.message()));
    }
    return send_response(250, "Requested file action okay, completed.");
  }

  /// @brief Handle the MKD command
  /// The MKD command creates a directory on the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_mkd(std::string_view arguments) {
    logger_.info("Handling mkd: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    std::error_code ec;
    if (std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File already exists.");
    }
    if (!std::filesystem::create_directory(full_path, ec)) {
      logger_.error("Failed to create directory: {}", ec.message());
      return send_response(550, "Failed to create directory.");
    }
    std::string message = full_path.string() + " created.";
    return send_response(257, message);
  }

  /// @brief Handle the RNFR command
  /// The RNFR command renames a file or directory on the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_rnfr(std::string_view arguments) {
    logger_.info("Handling rnfr: {}", arguments);
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    if (full_path == root_path_) {
      return send_response(550, "The root directory cannot be renamed.");
    }
    std::error_code ec;
    if (!std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File does not exist.");
    }
    rename_from_ = full_path.string();
    return send_response(350, "File exists, ready for destination name (RNTO).");
  }

  /// @brief Handle the RNTO command
  /// The RNTO command renames a file or directory on the server.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_rnto(std::string_view arguments) {
    logger_.info("Handling rnto: {}", arguments);
    if (rename_from_.empty()) {
      return send_response(503, "Bad sequence of commands.");
    }
    std::filesystem::path full_path;
    if (!get_path(arguments, full_path)) {
      return true;
    }
    const auto from = simplify(rename_from_), to = simplify(full_path);
    if (from != to && is_within(to, from)) {
      return send_response(550, "Cannot move a directory into itself.");
    }
    std::error_code ec;
    if (std::filesystem::exists(full_path, ec)) {
      return send_response(550, "File already exists.");
    }
    std::filesystem::rename(rename_from_.string(), full_path.string(), ec);
    if (ec) {
      logger_.error("Failed to rename file: {}", ec.message());
      return send_response(550, "Failed to rename file.");
    }
    rename_from_.clear();
    return send_response(250, "Rename successful.");
  }

  /// @brief Handle the NOOP command
  /// The NOOP command does nothing.
  /// @param arguments The arguments of the command
  /// @return True if the command was handled successfully, false otherwise
  bool handle_noop(std::string_view arguments) {
    logger_.info("Handling noop: {}", arguments);
    return send_response(200, "Command okay.");
  }

  /// @brief Handle unknown commands
  /// @param request The request to handle
  /// @return True if the command was handled successfully, false otherwise
  bool handle_unknown(std::string_view request) {
    logger_.error("Unknown request: '{}'", request);
    return send_response(500, "Syntax error, command unrecognized.");
  }

private:
  int id_;

  std::string local_ip_address_;

  std::string username_;
  std::string password_;

  std::filesystem::path root_path_; ///< absolute and normalized, as is the next one
  std::filesystem::path current_directory_;

  std::filesystem::path rename_from_;

  std::string requests_; ///< What was received of the next ones

  std::unique_ptr<TcpSocket> socket_;

  std::unique_ptr<TcpSocket> data_socket_;
  bool is_passive_data_connection_{false};

  // used when the data connection is passive
  TcpSocket passive_socket_;

  // used when the data connection is active
  std::string data_ip_address_;
  uint16_t data_port_{0};

  std::unique_ptr<Task> task_;
};

} // namespace espp
