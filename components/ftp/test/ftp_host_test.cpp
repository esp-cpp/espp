// Host tests for espp::FtpServer, with a client that talks to it over the
// loopback interface: that no client can leave the root directory or bring the
// server down, that files arrive, and that the server can be stopped.
//
//   ./run_host_tests.sh ftp

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#if !defined(_WIN32)
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <doctest/doctest.h>

#include "ftp_server.hpp"

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace {
int random_port() {
  static std::mt19937 generator{std::random_device{}()};
  return std::uniform_int_distribution<int>(20000, 45000)(generator);
}

std::string content_of(const fs::path &path) {
  std::ifstream file(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), {}};
}

// A directory with a root for the server, and something beside it
struct Place {
  fs::path base{fs::canonical(fs::temp_directory_path()) /
                ("espp_ftp_" + std::to_string(random_port()))};
  fs::path root{base / "root"};
  Place() {
    fs::remove_all(base);
    fs::create_directories(root / "sub" / "deep");
    fs::create_directories(base / "espp_private");
    fs::create_directories(base / "root2");
    std::ofstream(base / "espp_private" / "secret.txt") << "top secret";
    std::ofstream(root / "a.txt") << "aaa";
  }
  ~Place() {
    std::error_code ec;
    fs::remove_all(base, ec);
  }
};

struct Server {
  int port{0};
  std::unique_ptr<espp::FtpServer> ftp;
  explicit Server(const fs::path &root) {
    for (int i = 0; i < 20; i++) { // until there is a free port
      port = random_port();
      ftp = std::make_unique<espp::FtpServer>("127.0.0.1", static_cast<uint16_t>(port), root);
      if (ftp->start())
        return;
    }
    FAIL("no free port");
  }
};

// What comes from a socket until `done(text)`, or until nothing comes for 5 s
template <typename Done> std::string read_until(espp::TcpSocket &socket, const Done &done) {
  std::string text;
  socket.set_receive_timeout(0.1s);
  for (int i = 0; i < 50 && !done(text) && socket.is_connected();) {
    std::vector<uint8_t> data;
    if (socket.receive(data, 2000))
      text.append(data.begin(), data.end());
    else
      i++;
  }
  return text;
}

struct Client {
  espp::TcpSocket control{{.log_level = espp::Logger::Verbosity::NONE}};
  espp::TcpSocket listener{{.log_level = espp::Logger::Verbosity::NONE}}; ///< in the active mode
  std::unique_ptr<espp::TcpSocket> data;
  std::string rest; ///< of what was received

  explicit Client(const Server &server) {
    REQUIRE(control.connect({.ip_address = "127.0.0.1", .port = static_cast<size_t>(server.port)}));
    CHECK(response() == "220 Welcome to espp FTP server");
  }
  /// The next line that the server sends, or "" if there is none
  std::string response() {
    const auto is_line = [this](const std::string &text) {
      return (rest + text).find("\r\n") != std::string::npos;
    };
    rest += read_until(control, is_line);
    const auto end = rest.find("\r\n");
    if (end == std::string::npos)
      return "";
    const auto line = rest.substr(0, end);
    rest.erase(0, end + 2);
    return line;
  }
  void send(const std::string &command) { send_raw(command + "\r\n"); }
  void send_raw(const std::string &text) { CHECK(control.transmit(text, {})); }
  std::string operator()(const std::string &command) {
    send(command);
    return response();
  }
  int code(const std::string &command) { return std::atoi((*this)(command).c_str()); }
  /// Sends PASV, and connects to where the server says
  void passive() {
    std::string answer;
    for (int i = 0; i < 10 && answer.substr(0, 3) != "227"; i++) // until there is a free port
      answer = (*this)("PASV");
    int high = 0, low = 0;
    const auto at = answer.find("(127,0,0,1,");
    REQUIRE(at != std::string::npos);
    REQUIRE(std::sscanf(answer.c_str() + at, "(127,0,0,1,%d,%d)", &high, &low) == 2);
    data = std::make_unique<espp::TcpSocket>(
        espp::TcpSocket::Config{.log_level = espp::Logger::Verbosity::NONE});
    REQUIRE(data->connect({.ip_address = "127.0.0.1", .port = size_t(high * 256 + low)}));
  }
  /// Sends PORT, and listens there
  void active() {
    int port = 0;
    for (int i = 0; i < 20; i++) {
      port = random_port();
      listener.reinit();
      if (listener.bind(port) && listener.listen(1))
        break;
    }
    REQUIRE(code("PORT 127,0,0,1," + std::to_string(port / 256) + "," +
                 std::to_string(port % 256)) == 200);
    data.reset();
  }
  /// The connection that the server makes in the active mode
  void accept() {
    for (int i = 0; i < 50 && !data; i++) {
      if (espp::FtpClientSession::wait_readable(listener))
        data = listener.accept();
    }
    REQUIRE(data);
  }
  /// What a command sends over the data connection
  std::string receive(const std::string &command) {
    CHECK(code(command) == 150);
    accept();
    const auto text = read_until(*data, [](const std::string &) { return false; });
    data.reset();
    CHECK(response().substr(0, 3) == "226");
    return text;
  }
  void store(const std::string &name, const std::string &text) {
    CHECK(code("STOR " + name) == 150);
    accept();
    CHECK(data->transmit(text, {}));
    data.reset();
    CHECK(response().substr(0, 3) == "226");
  }
  std::string directory() {
    const auto answer = (*this)("PWD");
    return answer.substr(5, answer.find('"', 5) - 5);
  }
};
} // namespace

TEST_CASE("a client cannot leave the root directory") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  const auto root = place.root.string(),
             secret = (place.base / "espp_private" / "secret.txt").string();
  CHECK(client.directory() == root);
  CHECK(client.code("CDUP") == 550);
  CHECK(client.code("CWD ..") == 550);
  CHECK(client.code("CWD ../espp_private") == 550);
  CHECK(client.code("CWD sub/../../espp_private") == 550);
  CHECK(client.code("CWD " + place.base.string()) == 550);
  CHECK(client.code("CWD /") == 550);
  CHECK(client.code("CWD " + (place.base / "root2").string()) == 550); // begins like the root
  CHECK(client.directory() == root);
  for (const auto &path : {std::string("../espp_private/secret.txt"), secret}) {
    CHECK(client.code("SIZE " + path) == 550);
    CHECK(client.code("RETR " + path) == 550);
    CHECK(client.code("DELE " + path) == 550);
    CHECK(client.code("RNFR " + path) == 550);
  }
  CHECK(client.code("STOR ../new.txt") == 550);
  CHECK(client.code("MKD ../new") == 550);
  CHECK(client.code("RMD ../espp_private") == 550);
  CHECK(client.code("RNFR a.txt") == 350);
  CHECK(client.code("RNTO ../espp_private/a.txt") == 550);
  CHECK(content_of(secret) == "top secret");
  CHECK(!fs::exists(place.base / "new"));
  CHECK(!fs::exists(place.base / "new.txt"));
  // the root itself stays, too
  CHECK(client.code("RMD .") == 550);
  CHECK(client.code("RMD " + root) == 550);
  CHECK(client.code("RNFR .") == 550);
  CHECK(content_of(place.root / "a.txt") == "aaa");
}

TEST_CASE("a client can go around in the root directory") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  const auto root = place.root.string(), sub = (place.root / "sub").string(),
             deep = (place.root / "sub" / "deep").string();
  CHECK(client.code("CWD sub") == 250);
  CHECK(client.code("CWD deep") == 250);
  CHECK(client.directory() == deep);
  CHECK(client.code("CWD ..") == 250);
  CHECK(client.directory() == sub);
  CHECK(client.code("CDUP") == 250); // and not down into deep again
  CHECK(client.directory() == root);
  CHECK(client.code("CWD sub/") == 250);
  CHECK(client.directory() == sub);
  CHECK(client.code("CDUP") == 250);
  CHECK(client.directory() == root);
  CHECK(client.code("CWD " + deep) == 250);
  CHECK(client("SIZE ../../a.txt") == "213 3");
  CHECK(client.code("CWD " + root) == 250);
  CHECK(client.code("cwd sub") == 250); // commands are case insensitive
  CHECK(client("pwd") == client("PWD"));
  CHECK(client.code("CWD nowhere") == 550);
  CHECK(client.code("CWD ../a.txt") == 550);
}

TEST_CASE("no command brings the server down") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  CHECK(client.code("LIST") == 425); // where to?
  CHECK(client.code("RETR a.txt") == 425);
  CHECK(client.code("STOR b.txt") == 425);
  for (const auto *port : {"", " ", " a,b,c,d,e,f", " 1,2,3,4,5,", " 1,2,3,4,5", " 127,0,0,1,256,1",
                           " 127,0,0,1,4,1,7", " 127,0,0,1,99999999999,1", " -1,0,0,1,4,1"}) {
    CAPTURE(port);
    CHECK(client.code(std::string("PORT") + port) == 501);
  }
  CHECK(client.code("MKD no/such") == 550);
  CHECK(client.code("MKD sub") == 550); // there is one
  const std::string long_name(300, 'x');
  for (const auto *command : {"SIZE ", "RETR ", "DELE ", "CWD ", "MKD ", "RMD ", "RNFR "})
    CHECK(client.code(command + long_name) == 550);
  CHECK(client.code("SIZE") == 501);
  CHECK(client.code("SIZE ") == 550);
  CHECK(client.code("HELLO") == 500);
  // the file system would see only what is before the zero: ".." and "" here
  for (const auto *command : {"CWD ..", "SIZE ..", "RMD ", "RMD .", "DELE a.txt"})
    CHECK(client.code(command + std::string(1, '\0')) == 501);
  CHECK(client.directory() == place.root.string());
  // the directory that a client is in can go
  CHECK(client.code("CWD sub") == 250);
  CHECK(client.code("RMD .") == 250);
  CHECK(!fs::exists(place.root / "sub"));
  client.passive();
  CHECK(client.code("LIST") == 550);
  CHECK(client.code("CDUP") == 250);
  CHECK(content_of(place.root / "a.txt") == "aaa");
  CHECK(client.code("NOOP") == 200);
}

TEST_CASE("directories can be in each other deeply, and not in themselves") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  CHECK(client.code("MKD d") == 257);
  int depth = 1;
  for (; depth < 60 && client.code("CWD d") == 250; depth++)
    CHECK(client.code("MKD d") == 257);
  CHECK(depth == 60);
  CHECK(client.code("CWD " + place.root.string()) == 250);
  CHECK(client.code("RNFR d") == 350);
  CHECK(client.code("RNTO d/d/d/other") == 550);
  CHECK(client.code("RNTO D./d/other") == 550); // the same on FAT
  // other letters are another name for most file systems
  CHECK(client.code("RNFR a.txt") == 350);
  const bool is_same = fs::exists(place.root / "A.txt"); // for macOS and Windows
  CHECK(client.code("RNTO A.txt") == (is_same ? 550 : 250));
  CHECK(client.code("RNFR d") == 350);
  CHECK(client.code("RNTO e") == 250);
  CHECK(client.code("RMD e") == 250);
  CHECK(!fs::exists(place.root / "e"));
  CHECK(fs::exists(place.root / "sub" / "deep"));
}

#if !defined(_WIN32)
TEST_CASE("an upload that breaks off is an error for the client") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  for (const bool broken : {true, false}) {
    client.passive();
    CHECK(client.code("STOR c.bin") == 150);
    CHECK(client.data->transmit(std::string(10000, 'x'), {}));
    std::this_thread::sleep_for(50ms);
    if (broken) {
      // the connection is reset, and not closed
      const int copy = dup(client.data->native_handle());
      const linger reset{.l_onoff = 1, .l_linger = 0};
      setsockopt(copy, SOL_SOCKET, SO_LINGER, &reset, sizeof(reset));
      // (close() of the object would shut it down first, which is a normal end)
      const int nothing = open("/dev/null", O_RDONLY);
      dup2(nothing, client.data->native_handle());
      close(nothing);
      close(copy);
    }
    client.data.reset();
    CHECK(client.response().substr(0, 3) == (broken ? "426" : "226"));
  }
}
#endif

TEST_CASE("there is a limit for the number of clients") {
  const Place place;
  const Server server(place.root);
  std::vector<std::unique_ptr<Client>> clients;
  for (int i = 0; i < 10; i++)
    clients.push_back(std::make_unique<Client>(server));
  const auto greeting = [&] {
    espp::TcpSocket another({.log_level = espp::Logger::Verbosity::NONE});
    if (!another.connect({.ip_address = "127.0.0.1", .port = static_cast<size_t>(server.port)}))
      return std::string();
    return read_until(another, [](const std::string &text) { return text.size() > 2; })
        .substr(0, 3);
  };
  CHECK(greeting() == "421");
  for (const auto &client : clients)
    CHECK(client->code("NOOP") == 200);
  clients.pop_back();
  std::string code;
  for (int i = 0; i < 50 && code != "220"; i++) { // until the server has seen it
    std::this_thread::sleep_for(100ms);
    code = greeting();
  }
  CHECK(code == "220");
}

TEST_CASE("a client that has left makes room for the next one at once") {
  const Place place;
  const Server server(place.root);
  std::vector<std::unique_ptr<Client>> others;
  for (int i = 0; i < 9; i++)
    others.push_back(std::make_unique<Client>(server));
  for (int i = 0; i < 30; i++) {
    CAPTURE(i);
    Client last(server); // (it checks the welcome)
    if (i % 2)
      CHECK(last.code("QUIT") == 221);
  }
}

TEST_CASE("commands can come together and in parts") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  client.send_raw("NOOP\r\nSIZE a.txt\r\nNOOP\r\n");
  CHECK(client.response() == "200 Command okay.");
  CHECK(client.response() == "213 3");
  CHECK(client.response() == "200 Command okay.");
  client.send_raw("SIZE");
  std::this_thread::sleep_for(50ms);
  client.send_raw(" a.t");
  std::this_thread::sleep_for(50ms);
  client.send_raw("xt\r\nNOOP\n"); // and without \r
  CHECK(client.response() == "213 3");
  CHECK(client.response() == "200 Command okay.");
  client.send_raw(std::string(5000, 'x')); // one that has no end
  CHECK(client.response().substr(0, 3) == "500");
}

TEST_CASE("files go in both directions, in both modes") {
  const Place place;
  const Server server(place.root);
  Client client(server);
  std::string text(50000, ' ');
  for (size_t i = 0; i < text.size(); i++)
    text[i] = static_cast<char>(i * 7 + i / 256);
  for (const bool passive : {true, false}) {
    CAPTURE(passive);
    const auto connect = [&] { passive ? client.passive() : client.active(); };
    connect();
    client.store("sub/new.bin", text);
    CHECK(content_of(place.root / "sub" / "new.bin") == text);
    CHECK(client("SIZE sub/new.bin") == "213 50000");
    connect();
    CHECK(client.receive("RETR sub/new.bin") == text);
    connect();
    const auto listing = client.receive("LIST");
    CHECK(listing.find("a.txt") != std::string::npos);
    CHECK(listing.find("sub") != std::string::npos);
    CHECK(client.code("RNFR sub/new.bin") == 350);
    CHECK(client.code("RNTO sub/deep/old.bin") == 250);
    CHECK(content_of(place.root / "sub" / "deep" / "old.bin") == text);
    CHECK(client.code("DELE sub/deep/old.bin") == 250);
    CHECK(!fs::exists(place.root / "sub" / "deep" / "old.bin"));
    CHECK(client.code("MKD sub/other") == 257);
    CHECK(client.code("RMD sub/other") == 250);
    CHECK(!fs::exists(place.root / "sub" / "other"));
  }
}

TEST_CASE("the server can be stopped and started again, whatever its clients do") {
  const Place place;
  Server server(place.root);
  const auto stop = [&] {
    const auto start = std::chrono::steady_clock::now();
    server.ftp->stop();
    CHECK(std::chrono::steady_clock::now() - start < 5s);
  };
  stop(); // without a client
  CHECK(server.ftp->start());
  {
    std::ofstream(place.root / "large.bin") << std::string(20000000, 'x');
    Client reading(server);
    reading.passive();
    CHECK(reading.code("RETR large.bin") == 150); // but it reads nothing
    Client distant(server);
    CHECK(distant.code("PORT 10,255,255,1,100,1") == 200); // nobody is there
    CHECK(distant.code("LIST") == 150);
    std::this_thread::sleep_for(100ms);
    stop();
  }
  CHECK(server.ftp->start());
  {
    Client idle(server), waiting(server), sending(server);
    CHECK(waiting.code("PASV") == 227);
    CHECK(waiting.code("LIST") == 150); // but it does not connect
    sending.passive();
    CHECK(sending.code("STOR b.txt") == 150); // but nothing comes
    stop();
  }
  CHECK(server.ftp->start());
  Client client(server);
  CHECK(client.code("NOOP") == 200);
}

#if !defined(_WIN32)
TEST_CASE("sockets can have handles that are too large for select()") {
  rlimit limit{};
  REQUIRE(getrlimit(RLIMIT_NOFILE, &limit) == 0);
  const rlimit before = limit;
  limit.rlim_cur = std::max<rlim_t>(limit.rlim_cur, FD_SETSIZE + 100);
  if (setrlimit(RLIMIT_NOFILE, &limit) != 0) {
    MESSAGE("this system does not let a program have so many handles");
    return;
  }
  std::vector<int> handles; // takes all the small ones
  do {
    handles.push_back(open("/dev/null", O_RDONLY));
  } while (handles.back() >= 0 && handles.back() < FD_SETSIZE);
  CHECK(handles.back() >= FD_SETSIZE);
  {
    const Place place;
    std::ofstream(place.root / "large.bin") << std::string(20000000, 'x');
    Server server(place.root);
    Client client(server), reading(server);
    client.passive();
    client.store("b.txt", "bbb");
    client.active();
    CHECK(client.receive("RETR b.txt") == "bbb");
    reading.passive();
    CHECK(reading.code("RETR large.bin") == 150); // but it reads nothing
    std::this_thread::sleep_for(1s);              // until there is no room for more
    const auto start = std::chrono::steady_clock::now();
    server.ftp->stop();
    CHECK(std::chrono::steady_clock::now() - start < 2s);
  }
  for (const int handle : handles)
    close(handle);
  setrlimit(RLIMIT_NOFILE, &before);
}
#endif
