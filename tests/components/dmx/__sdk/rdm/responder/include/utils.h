#pragma once
#include <cstring>
#include <map>
#include <utility>
#include <esp_dmx.h>

// Only the host test's parameter store and dispatch boundary are modeled.
using rdm_sub_device_t = uint16_t;
using rdm_pid_t = uint16_t;
struct dmx_rx_lease_t {};
struct rdm_header_t {
  rdm_sub_device_t sub_device;
  rdm_pid_t pid;
  uint8_t pdl;
};
struct rdm_parameter_definition_t {
  uint8_t pid_cc, ds;
  struct {
    struct {
      const char *format;
    } request, response;
    size_t (*handler)(dmx_port_t, const rdm_parameter_definition_t *, const rdm_header_t *, const dmx_rx_lease_t *);
  } get, set;
  uint8_t pdl_size;
  uint32_t max_value, min_value, default_value;
  uint8_t units, prefix;
  const char *description;
};
enum {
  RDM_SUB_DEVICE_ROOT = 0,
  // Constants from esp_dmx src/rdm/include/types.h used by the existing capacity assertions.
  RDM_SUB_DEVICE_MAX = 513,
  RDM_PID_MANUFACTURER_SPECIFIC_END = 0xffdf,
  RDM_SUB_DEVICE_ALL = 0xffff,
  RDM_PID_SUPPORTED_PARAMETERS = 0x0050,
  RDM_PID_IDENTIFY_DEVICE = 0x1000,
  RDM_PRODUCT_CATEGORY_DATA = 0x0800,
  RDM_CC_GET = 1,
  RDM_CC_GET_SET = 3,
  RDM_DS_UNSIGNED_WORD = 5,
  RDM_UNITS_NONE = 0,
  RDM_PREFIX_NONE = 0,
  RDM_NR_UNKNOWN_PID = 0,
  RDM_NR_FORMAT_ERROR = 1,
  RDM_NR_HARDWARE_FAULT = 2,
  RDM_NR_DATA_OUT_OF_RANGE = 6,
  RDM_NR_SUB_DEVICE_OUT_OF_RANGE = 9,
  DMX_PARAMETER_TYPE_NULL = 0,
  DMX_PARAMETER_TYPE_DYNAMIC = 1,
  DMX_PARAMETER_TYPE_STATIC = 3,
};
#ifdef DMX_HOST_IDENTIFY_TEST
extern "C" bool rdm_subdevice_parameter_clone(dmx_port_t, rdm_sub_device_t, rdm_pid_t);
#endif
#define DMX_HAS_TRY_SNAPSHOT
struct dmx_parameter_snapshot_item_t {
  rdm_sub_device_t sub_device;
  rdm_pid_t pid;
  void *destination;
  size_t size;
};
namespace dmx_test {
inline uint64_t version = 0;
inline unsigned reads = 0;
inline bool fail_copy = false;
struct Parameter {
  size_t size;
  uint16_t value;
  const rdm_parameter_definition_t *definition{nullptr};
};
inline std::map<std::pair<rdm_sub_device_t, rdm_pid_t>, Parameter> parameters;
inline uint16_t request_address{0};
inline unsigned parameter_writes{0};
inline bool fail_parameter_write{false};
}  // namespace dmx_test

inline bool dmx_parameter_add(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid, int, void *value, size_t size) {
  dmx_test::Parameter param{size, 0};
  if (size == sizeof(param.value))
    std::memcpy(&param.value, value, size);
  const bool added = dmx_test::parameters.emplace(std::make_pair(sub, pid), param).second;
  if (added)
    ++dmx_test::version;
  return added;
}
inline bool dmx_parameter_exists(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid) {
  return dmx_test::parameters.contains({sub, pid});
}
inline bool dmx_sub_device_exists(dmx_port_t, rdm_sub_device_t sub) {
  const auto it = dmx_test::parameters.lower_bound({sub, 0});
  return it != dmx_test::parameters.end() && it->first.first == sub;
}
inline size_t dmx_parameter_size(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid) {
  const auto it = dmx_test::parameters.find({sub, pid});
  return it == dmx_test::parameters.end() ? 0 : it->second.size;
}
inline size_t dmx_parameter_copy(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid, void *value, size_t size) {
  if (size != sizeof(uint16_t) || dmx_parameter_size(0, sub, pid) != size)
    return 0;
  std::memcpy(value, &dmx_test::parameters.at({sub, pid}).value, size);
  return size;
}
inline size_t dmx_parameter_set(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid, const void *value, size_t size) {
  if (dmx_test::fail_parameter_write || size != sizeof(uint16_t) || dmx_parameter_size(0, sub, pid) != size)
    return 0;
  std::memcpy(&dmx_test::parameters.at({sub, pid}).value, value, size);
  ++dmx_test::version;
  ++dmx_test::parameter_writes;
  return size;
}
inline bool dmx_parameter_try_snapshot(dmx_port_t port, const dmx_parameter_snapshot_item_t *items, size_t count,
                                       uint64_t *version) {
  if (count > 1 || (count && dmx_test::fail_copy))
    return false;
  if (count) {
    ++dmx_test::reads;
    if (dmx_parameter_copy(port, items->sub_device, items->pid, items->destination, items->size) != items->size)
      return false;
  }
  *version = dmx_test::version;
  return true;
}
inline bool rdm_definition_set(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid,
                               const rdm_parameter_definition_t *definition) {
  dmx_test::parameters.at({sub, pid}).definition = definition;
  return true;
}
inline size_t rdm_write_ack(dmx_port_t, const rdm_header_t *, const char *, const void *, size_t) { return 1; }
inline size_t rdm_write_nack_reason(dmx_port_t, const rdm_header_t *, int) { return 0; }
inline const rdm_parameter_definition_t *rdm_definition_get(dmx_port_t, rdm_sub_device_t sub, rdm_pid_t pid) {
  static const rdm_parameter_definition_t supported{
      .get = {.handler = [](dmx_port_t, const rdm_parameter_definition_t *, const rdm_header_t *,
                            const dmx_rx_lease_t *) -> size_t { return 0; }}};
  if (sub == RDM_SUB_DEVICE_ROOT && pid == RDM_PID_SUPPORTED_PARAMETERS)
    return &supported;
  return dmx_test::parameters.at({sub, pid}).definition;
}
inline size_t rdm_read_pd_with_lease(dmx_port_t, const dmx_rx_lease_t *, const char *, void *value, size_t size) {
  if (size != sizeof(uint16_t))
    return 0;
  std::memcpy(value, &dmx_test::request_address, size);
  return size;
}
inline bool rdm_set_shared_subdevice_pid_range(dmx_port_t, rdm_pid_t, rdm_pid_t) { return true; }
inline bool dmx_sub_device_set_index_capacity(dmx_port_t, size_t) { return true; }
inline bool rdm_receive_request(dmx_port_t, TickType_t) { return false; }
inline bool rdm_send_response(dmx_port_t) { return false; }
