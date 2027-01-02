// Host tests for espp::UdpSocket, over the loopback interface: which port a client gets.
//
//   ./run_host_tests.sh socket

#include <cstddef>
#include <cstdint>
#include <memory>
#include <set>
#include <vector>

#include <doctest/doctest.h>

#include "udp_socket.hpp"

using espp::UdpSocket;

namespace {
std::unique_ptr<UdpSocket> make_socket() {
  return std::make_unique<UdpSocket>(
      UdpSocket::Config{.log_level = espp::Logger::Verbosity::ERROR});
}

std::size_t port_of(UdpSocket &socket) {
  const auto info = socket.get_ipv4_info();
  return info ? info->port : 0;
}

// one that only has the loopback address, and a port that nobody can share, as the wakeup
// socket of espp::SocketReactor
std::unique_ptr<UdpSocket> make_loopback_socket() {
  auto socket = make_socket();
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  REQUIRE(socket->disable_reuse());
  REQUIRE(::bind(socket->native_handle(), reinterpret_cast<const sockaddr *>(&address),
                 sizeof(address)) == 0);
  return socket;
}
} // namespace

TEST_CASE("the port that the system chooses for a socket is its own") {
  const auto server = make_loopback_socket();
  const UdpSocket::SendConfig to_server{.ip_address = "127.0.0.1", .port = port_of(*server)};
  std::set<std::size_t> taken{port_of(*server)};
  std::vector<std::unique_ptr<UdpSocket>> others;
  for (int i = 0; i < 90; i++) {
    others.push_back(make_loopback_socket());
    taken.insert(port_of(*others.back()));
    others.push_back(make_socket());
    REQUIRE(others.back()->send("x", to_server));
    taken.insert(port_of(*others.back()));
  }
  CHECK(taken.size() == others.size() + 1);
  // There are 16384 ports to choose from, or some more. So one of these would get a port that
  // is taken with near certainty, and the responses would go to the other one
  int shared = 0, without = 0;
  for (int i = 0; i < 2000; i++) {
    const auto client = make_socket();
    if (i % 2) {
      REQUIRE(client->set_reuse_address(false)); // (there is SO_REUSEPORT, too)
    }
    REQUIRE(client->send("x", to_server));
    const auto port = port_of(*client);
    shared += taken.count(port) > 0;
    without += port == 0;
  }
  CHECK(shared == 0);
  CHECK(without == 0);
}

TEST_CASE("a port that was asked for can be shared, also after sending from it") {
  const auto first = make_socket(), second = make_socket();
  const std::size_t port = port_of(*make_loopback_socket()); // a free one
  REQUIRE(first->bind({.port = port, .buffer_size = 1}));
  CHECK(first->send("x", {.ip_address = "127.0.0.1", .port = port}));
  CHECK(port_of(*first) == port);
  CHECK(second->bind({.port = port, .buffer_size = 1})); // as for multicast
}

TEST_CASE("a send that fails does not change whether the port can be shared") {
  const auto other = make_socket();
  const std::size_t port = port_of(*make_loopback_socket()); // a free one
  REQUIRE(other->bind({.port = port, .buffer_size = 1}));
  for (const bool reuse : {true, false}) {
    CAPTURE(reuse);
    const auto socket = make_socket();
    if (!reuse) {
      REQUIRE(socket->disable_reuse());
    }
    // more than a datagram can have
    CHECK(
        !socket->send(std::vector<std::uint8_t>(70000), {.ip_address = "127.0.0.1", .port = port}));
    if (port_of(*socket) == 0) { // (Linux has chosen one all the same)
      CHECK(socket->bind({.port = port, .buffer_size = 1}) == reuse);
    }
  }
}
