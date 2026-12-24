#pragma once
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <deque>
#include <vector>
#include "freertos/FreeRTOS.h"

using dmx_port_t = unsigned int;
enum dmx_err_t {
  DMX_OK = 0,
  DMX_ERR_TIMEOUT,
  DMX_ERR_UART_OVERFLOW,
  DMX_ERR_IMPROPER_SLOT,
  DMX_ERR_NOT_ENOUGH_SLOTS,
  DMX_FAIL = -1,
};
struct dmx_packet_t {
  dmx_err_t err;
  int sc;
  size_t size;
  bool is_rdm;
};
struct dmx_config_t {
  int interrupt_flags;
  uint32_t root_device_parameter_count;
  uint32_t sub_device_parameter_count;
  uint16_t model_id;
  uint16_t product_category;
  uint32_t software_version_id;
  const char *software_version_label;
  uint32_t queue_size_max;
  bool rx_dmx_only;
};
struct __attribute__((packed)) dmx_personality_t {
  uint8_t : 8;
  uint16_t footprint;
  char description[33];
};
using dmx_rx_ready_callback_t = void (*)(dmx_port_t, void *, BaseType_t *);
inline constexpr dmx_config_t DMX_CONFIG_DEFAULT{0, 32, 0, 0, 0x0100, 0x040100, "4.1.0 " __DATE__, 32, false};
enum { DMX_PACKET_SIZE = 513 };
#define DMX_HAS_RECEIVE_INTO
#define DMX_HAS_AUTO_TX
enum dmx_receive_result_t { DMX_RX_EMPTY, DMX_RX_COPIED, DMX_RX_REJECTED, DMX_RX_FAILED };
enum dmx_auto_phase_t {
  DMX_AUTO_STOPPED,
  DMX_AUTO_INTERVAL,
  DMX_AUTO_BREAK,
  DMX_AUTO_MAB,
  DMX_AUTO_DATA,
  DMX_AUTO_RESERVED,
  DMX_AUTO_RDM_TX,
  DMX_AUTO_RDM_WAIT,
  DMX_AUTO_FAULT
};

struct dmx_auto_status_t {
  dmx_auto_phase_t phase;
  uint32_t effective_us;
  uint64_t version, started, completed;
  bool stopping, clamped, missed_refresh;
};
inline TickType_t pdMS_TO_TICKS(uint32_t ms) { return ms; }
namespace dmx_test {
inline bool running = false;
inline bool fail_start = false;
inline bool fail_receive = false;
inline std::vector<uint8_t> master;
inline unsigned sent = 0;
inline uint8_t channel_one = 0;
inline std::deque<std::vector<uint8_t>> frames;
inline std::vector<uint8_t> snapshot;
inline bool busy = false;
inline TickType_t wait_ticks = 0;
inline size_t written_size = 0;
inline size_t sent_size = 0;
inline dmx_rx_ready_callback_t rx_callback = nullptr;
inline void *rx_context = nullptr;
inline dmx_port_t callback_port = 0;
}  // namespace dmx_test
extern "C" {
inline bool dmx_driver_install(dmx_port_t, const dmx_config_t *, const dmx_personality_t *, int) { return true; }
inline bool dmx_set_pin(dmx_port_t, int, int, int) { return true; }
inline bool dmx_set_rx_ready_callback(dmx_port_t port, dmx_rx_ready_callback_t callback, void *context) {
  dmx_test::callback_port = port;
  dmx_test::rx_callback = callback;
  dmx_test::rx_context = callback != nullptr ? context : nullptr;
  return true;
}
inline bool dmx_driver_delete(dmx_port_t) {
  dmx_test::rx_callback = nullptr;
  dmx_test::rx_context = nullptr;
  return true;
}
inline size_t dmx_receive_dmx(dmx_port_t, dmx_packet_t *packet, size_t, TickType_t) {
  if (dmx_test::frames.empty())
    return 0;
  dmx_test::snapshot = dmx_test::frames.front();
  dmx_test::frames.pop_front();
  packet->err = DMX_OK;
  packet->sc = dmx_test::snapshot[0];
  packet->size = dmx_test::snapshot.size();
  return packet->size;
}
inline dmx_receive_result_t dmx_receive_dmx_into(dmx_port_t port, void *data, size_t capacity, int sc,
                                                 dmx_packet_t *packet, TickType_t wait) {
  if (dmx_test::fail_receive) {
    // A failed lease release can follow a completed copy.
    std::fill_n(static_cast<uint8_t *>(data), capacity, 99);
    return DMX_RX_FAILED;
  }
  const auto size = dmx_receive_dmx(port, packet, capacity, wait);
  if (!size)
    return DMX_RX_EMPTY;
  if (packet->err != DMX_OK || packet->sc != sc)
    return DMX_RX_REJECTED;
  std::copy_n(dmx_test::snapshot.begin(), std::min(capacity, size), static_cast<uint8_t *>(data));
  return DMX_RX_COPIED;
}
#define DMX_HAS_TX_IS_IDLE 1  // NOLINT: preprocessor capability macro

namespace dmx_test {
inline bool fail_update = false;
inline bool fail_stop = false;
inline bool auto_fault = false;
inline bool tx_failed = false;
}  // namespace dmx_test

inline bool dmx_tx_is_idle(dmx_port_t) { return !dmx_test::busy && !dmx_test::running; }

inline bool dmx_auto_start(dmx_port_t, const void *frame, size_t size, uint32_t, bool mixed) {
  if (mixed || dmx_test::fail_start || dmx_test::running || dmx_test::busy)
    return false;
  const auto *bytes = static_cast<const uint8_t *>(frame);
  dmx_test::master.assign(bytes, bytes + size);
  dmx_test::running = true;
  return true;
}
inline bool dmx_auto_update(dmx_port_t, size_t offset, const void *values, size_t count) {
  if (!dmx_test::running || dmx_test::fail_update || offset >= dmx_test::master.size() ||
      count > dmx_test::master.size() - offset)
    return false;
  std::copy_n(static_cast<const uint8_t *>(values), count, dmx_test::master.begin() + offset);
  return true;
}
inline bool dmx_auto_status(dmx_port_t, dmx_auto_status_t *status) {
  *status = {dmx_test::running ? (dmx_test::auto_fault ? DMX_AUTO_FAULT : DMX_AUTO_INTERVAL) : DMX_AUTO_STOPPED,
             25000,
             0,
             0,
             0,
             false,
             false,
             false};
  return true;
}
inline bool dmx_auto_stop(dmx_port_t, TickType_t) {
  if (dmx_test::fail_stop)
    return false;
  dmx_test::running = false;
  return true;
}
inline size_t dmx_read(dmx_port_t, void *data, size_t size) {
  size = std::min(size, dmx_test::snapshot.size());
  std::copy_n(dmx_test::snapshot.begin(), size, static_cast<uint8_t *>(data));
  return size;
}
inline bool dmx_wait_sent(dmx_port_t, TickType_t ticks) {
  dmx_test::wait_ticks = ticks;
  return !dmx_test::busy && !dmx_test::tx_failed;
}
inline size_t dmx_write(dmx_port_t, const void *data, size_t size) {
  dmx_test::channel_one = static_cast<const uint8_t *>(data)[1];
  dmx_test::written_size = size;
  return size;
}
inline size_t dmx_send_num(dmx_port_t, size_t size) {
  dmx_test::tx_failed = false;
  dmx_test::sent++;
  dmx_test::sent_size = size;
  return size;
}
}
