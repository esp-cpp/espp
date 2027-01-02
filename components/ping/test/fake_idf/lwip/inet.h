#pragma once

// the part of lwIP's addresses that the ping component uses

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <stdint.h>
#include <sys/socket.h>

typedef struct {
  uint32_t addr;
} ip4_addr_t;
typedef ip4_addr_t ip_addr_t;
#define IPADDR4_INIT(value)                                                                        \
  { value }
#define IP_ADDR4(address, a, b, c, d)                                                              \
  ((address)->addr = (uint32_t)(a) | (uint32_t)(b) << 8 | (uint32_t)(c) << 16 | (uint32_t)(d) << 24)
static inline int ip4addr_aton(const char *text, ip4_addr_t *address) {
  return inet_pton(AF_INET, text, &address->addr) == 1;
}
