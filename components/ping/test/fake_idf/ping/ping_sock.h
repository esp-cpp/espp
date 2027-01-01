#pragma once

// A simulation of ESP-IDF's esp_ping (components/lwip/apps/ping/ping_sock.c), with the
// same rules:
// - a session has a task of its own, which calls the callbacks;
// - esp_ping_stop() only tells it to send no more: it still waits for the current
//   reply and the interval, and then calls on_ping_end();
// - esp_ping_delete_session() only tells it to free itself, which it does when it is
//   not sending;
// - the profiles for the sequence number and the TTL have 16 and 8 bits.

#include <stddef.h>
#include <stdint.h>

#include "lwip/inet.h"

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)

typedef void *esp_ping_handle_t;
typedef struct {
  void *cb_args;
  void (*on_ping_success)(esp_ping_handle_t, void *);
  void (*on_ping_timeout)(esp_ping_handle_t, void *);
  void (*on_ping_end)(esp_ping_handle_t, void *);
} esp_ping_callbacks_t;
typedef struct {
  uint32_t count, interval_ms, timeout_ms, data_size;
  int tos, ttl;
  ip_addr_t target_addr;
  uint32_t task_stack_size, task_prio, interface;
} esp_ping_config_t;
#define ESP_PING_DEFAULT_CONFIG()                                                                  \
  { 5, 1000, 1000, 64, 0, 64, {0}, 2048, 2, 0 }
typedef enum {
  ESP_PING_PROF_SEQNO,
  ESP_PING_PROF_TOS,
  ESP_PING_PROF_TTL,
  ESP_PING_PROF_REQUEST,
  ESP_PING_PROF_REPLY,
  ESP_PING_PROF_IPADDR,
  ESP_PING_PROF_SIZE,
  ESP_PING_PROF_TIMEGAP,
  ESP_PING_PROF_DURATION
} esp_ping_profile_t;

esp_err_t esp_ping_new_session(const esp_ping_config_t *config,
                               const esp_ping_callbacks_t *callbacks, esp_ping_handle_t *handle);
esp_err_t esp_ping_delete_session(esp_ping_handle_t handle);
esp_err_t esp_ping_start(esp_ping_handle_t handle);
esp_err_t esp_ping_stop(esp_ping_handle_t handle);
esp_err_t esp_ping_get_profile(esp_ping_handle_t handle, esp_ping_profile_t profile, void *data,
                               uint32_t size);
