
#include "dmx.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"

#include <algorithm>
#include <cmath>

#ifdef USE_ESP32
#include "driver/uart.h"
#include "soc/soc_caps.h"
#endif

#ifdef ESPHOME_DMX_HAS_RDM
#include "dmx/include/service.h"
#include "rdm/responder/include/utils.h"
#include <cstdio>
#endif

namespace esphome::dmx {

ESPHOME_LOG_TAG(TAG, "dmx");

#ifdef ESPHOME_DMX_HAS_RDM
// Manufacturer-specific PID range for RX sensor channels.
static constexpr rdm_pid_t RDM_CHANNEL_PID_BASE = 0x8001;
static constexpr size_t RDM_MAX_CHANNELS = 104;
// esp_dmx registers 11 root parameters with the configuration used below:
// DISC_UNIQUE_BRANCH, DISC_MUTE, DISC_UN_MUTE, DEVICE_INFO, SOFTWARE_VERSION_LABEL,
// IDENTIFY_DEVICE, QUEUED_MESSAGE, MANUFACTURER_LABEL, DEVICE_LABEL,
// SUPPORTED_PARAMETERS, and PARAMETER_DESCRIPTION. The component installs no
// personalities, so DMX_START_ADDRESS and personality parameters are not added.
static constexpr uint32_t RDM_BASE_ROOT_PARAMETER_COUNT = 11;
static constexpr uint32_t RDM_ROOT_DEVICE_PARAMETER_CAPACITY =
    RDM_BASE_ROOT_PARAMETER_COUNT + RDM_MAX_CHANNELS;
static constexpr uint32_t RDM_SUB_DEVICE_PARAMETER_CAPACITY = 8;
static constexpr uint16_t RDM_REGISTRATION_PARAMETER_ADDED = 1U << 0;
static constexpr uint16_t RDM_REGISTRATION_DEFINITION_REGISTERED = 1U << 1;
static constexpr uint16_t RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED = 1U << 2;
static constexpr uint16_t RDM_REGISTRATION_DEFINITION_SET_ERROR_LOGGED = 1U << 3;
static constexpr uint16_t RDM_REGISTRATION_ROOT_PARAMETER_ADDED = 1U << 4;
static constexpr uint16_t RDM_REGISTRATION_ROOT_DEFINITION_SET = 1U << 5;
static constexpr uint16_t RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADDED = 1U << 6;
static constexpr uint16_t RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINED = 1U << 7;
static constexpr uint16_t RDM_REGISTRATION_ROOT_PARAMETER_ADD_ERROR_LOGGED = 1U << 8;
static constexpr uint16_t RDM_REGISTRATION_ROOT_DEFINITION_ERROR_LOGGED = 1U << 9;
static constexpr uint16_t RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADD_ERROR_LOGGED = 1U << 10;
static constexpr uint16_t RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINE_ERROR_LOGGED = 1U << 11;

#if defined(USE_SENSOR) && defined(USE_NUMBER)
struct RdmAddressRange {
  uint16_t min;
  uint16_t max;
};

// Get the valid integer DMX address range supported by a Number entity.
static bool get_number_address_range(const number::Number *number_entity, RdmAddressRange &range) {
  if (number_entity == nullptr) {
    return false;
  }

  const float min_value = number_entity->traits.get_min_value();
  const float max_value = number_entity->traits.get_max_value();

  if (!std::isfinite(min_value) || !std::isfinite(max_value)) {
    return false;
  }

  const float min_address = std::max(1.0f, std::ceil(min_value));
  const float max_address = std::min(512.0f, std::floor(max_value));

  if (min_address > max_address) {
    return false;
  }

  range.min = static_cast<uint16_t>(min_address);
  range.max = static_cast<uint16_t>(max_address);
  return true;
}
#endif

static bool is_channel_pid(rdm_pid_t pid) {
  return pid >= RDM_CHANNEL_PID_BASE && pid < RDM_CHANNEL_PID_BASE + RDM_MAX_CHANNELS;
}

static bool is_minimum_supported_pid(rdm_pid_t pid) {
  switch (pid) {
    case RDM_PID_DISC_UNIQUE_BRANCH:
    case RDM_PID_DISC_MUTE:
    case RDM_PID_DISC_UN_MUTE:
    case RDM_PID_SUPPORTED_PARAMETERS:
    case RDM_PID_PARAMETER_DESCRIPTION:
    case RDM_PID_DEVICE_INFO:
    case RDM_PID_SOFTWARE_VERSION_LABEL:
    case RDM_PID_DMX_START_ADDRESS:
    case RDM_PID_IDENTIFY_DEVICE:
      return true;
    default:
      return false;
  }
}

// esp_dmx's default handler enumerates the addressed device's parameter slots.
// Channel PIDs are root prototypes for dispatch and PARAMETER_DESCRIPTION, so
// expose the root's original list and the common channel-PID list separately.
static size_t dmx_supported_parameters_get_handler(dmx_port_t dmx_num,
                                                   const rdm_parameter_definition_t *definition,
                                                   const rdm_header_t *header, const dmx_rx_lease_t *lease) {
  (void) lease;
  if (definition == nullptr || header == nullptr) {
    return 0;
  }
  if (header->sub_device == RDM_SUB_DEVICE_ALL) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_SUB_DEVICE_OUT_OF_RANGE);
  }

  std::array<uint16_t, RDM_ROOT_DEVICE_PARAMETER_CAPACITY> pids{};
  size_t pid_count = 0;
  for (uint32_t index = 0; index < RDM_ROOT_DEVICE_PARAMETER_CAPACITY; index++) {
    const rdm_pid_t pid = dmx_parameter_at(dmx_num, RDM_SUB_DEVICE_ROOT, index);
    if (pid == 0) {
      break;
    }

    const bool include = header->sub_device == RDM_SUB_DEVICE_ROOT
                             ? !is_channel_pid(pid) && !is_minimum_supported_pid(pid)
                             : is_channel_pid(pid);
    if (include) {
      pids[pid_count++] = pid;
    }
  }

  return rdm_write_ack(dmx_num, header, definition->get.response.format, pids.data(), pid_count * sizeof(uint16_t));
}

static constexpr rdm_parameter_definition_t RDM_SUPPORTED_PARAMETERS_DEFINITION = {
    .pid_cc = RDM_CC_GET,
    .ds = RDM_DS_UNSIGNED_WORD,
    .get = {.request = {.format = nullptr},
            .response = {.format = "w"},
            .handler = dmx_supported_parameters_get_handler},
    .set = {.request = {.format = nullptr}, .response = {.format = nullptr}, .handler = nullptr},
    .pdl_size = 0,
    .max_value = 0,
    .min_value = 0,
    .default_value = 0,
    .units = RDM_UNITS_NONE,
    .prefix = RDM_PREFIX_NONE,
    .description = nullptr,
};

static size_t dmx_channel_get_handler(dmx_port_t dmx_num, const rdm_parameter_definition_t *definition,
                                      const rdm_header_t *header, const dmx_rx_lease_t *lease) {
  (void) lease;
  if (definition == nullptr || header == nullptr) {
    return 0;
  }
  if (header->sub_device == RDM_SUB_DEVICE_ALL) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_SUB_DEVICE_OUT_OF_RANGE);
  }
  if (header->sub_device == RDM_SUB_DEVICE_ROOT) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_UNKNOWN_PID);
  }
  if (!dmx_sub_device_exists(dmx_num, header->sub_device)) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_SUB_DEVICE_OUT_OF_RANGE);
  }
  if (!dmx_parameter_exists(dmx_num, header->sub_device, header->pid)) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_UNKNOWN_PID);
  }

  uint16_t value = 0;
  if (dmx_parameter_copy(dmx_num, header->sub_device, header->pid, &value, sizeof(value)) != sizeof(value)) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_HARDWARE_FAULT);
  }
  return rdm_write_ack(dmx_num, header, definition->get.response.format, &value, sizeof(value));
}

// This handler is called for SET_COMMAND.
static size_t dmx_dynamic_channel_set_handler(dmx_port_t dmx_num, const rdm_parameter_definition_t *definition,
                                              const rdm_header_t *header, const dmx_rx_lease_t *lease) {
  if (header == nullptr || definition == nullptr) {
    return 0;
  }

  if (header->pdl != sizeof(uint16_t)) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_FORMAT_ERROR);
  }

  uint16_t address = 0;
  const size_t read_size = rdm_read_pd_with_lease(dmx_num, lease, "w", &address, header->pdl);

  if (read_size != sizeof(address)) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_FORMAT_ERROR);
  }

  // Reject addresses outside the range advertised by this RDM parameter.
  if (address < definition->min_value || address > definition->max_value) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_DATA_OUT_OF_RANGE);
  }

  if (header->sub_device == RDM_SUB_DEVICE_ROOT) {
    return rdm_write_nack_reason(dmx_num, header, RDM_NR_UNKNOWN_PID);
  }

  if (header->sub_device == RDM_SUB_DEVICE_ALL) {
    // Each channel PID is registered on exactly one sub-device: PID
    // RDM_CHANNEL_PID_BASE + i belongs to sub-device i + 1 (see
    // register_rdm_channels_()). Address that sub-device directly. Probing
    // all 512 sub-device numbers takes longer than the 2 ms a responder has
    // to answer, so the response comes too late for the controller.
    if (!is_channel_pid(header->pid)) {
      return rdm_write_nack_reason(dmx_num, header, RDM_NR_UNKNOWN_PID);
    }
    const rdm_sub_device_t owner = static_cast<rdm_sub_device_t>(header->pid - RDM_CHANNEL_PID_BASE + 1);
    if (!dmx_parameter_exists(dmx_num, owner, header->pid)) {
      return rdm_write_nack_reason(dmx_num, header, RDM_NR_UNKNOWN_PID);
    }
    if (dmx_parameter_size(dmx_num, owner, header->pid) != sizeof(address) ||
        dmx_parameter_set(dmx_num, owner, header->pid, &address, sizeof(address)) != sizeof(address)) {
      return rdm_write_nack_reason(dmx_num, header, RDM_NR_HARDWARE_FAULT);
    }
  } else {
    if (!dmx_parameter_exists(dmx_num, header->sub_device, header->pid)) {
      return rdm_write_nack_reason(dmx_num, header, RDM_NR_UNKNOWN_PID);
    }
    if (dmx_parameter_set(dmx_num, header->sub_device, header->pid, &address, sizeof(address)) != sizeof(address)) {
      return rdm_write_nack_reason(dmx_num, header, RDM_NR_HARDWARE_FAULT);
    }
  }

  return rdm_write_ack(dmx_num, header, nullptr, nullptr, 0);
}
static rdm_parameter_definition_t make_channel_definition(RdmChannelType type, const char *description,
                                                          uint16_t min_value, uint16_t max_value,
                                                          uint16_t default_value) {
  rdm_parameter_definition_t definition{};

  definition.pid_cc = type == RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC ? RDM_CC_GET_SET : RDM_CC_GET;
  definition.ds = RDM_DS_UNSIGNED_WORD;

  definition.get = {
      .request = {.format = nullptr},
      .response = {.format = "w"},
      .handler = dmx_channel_get_handler,
  };

  if (type == RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC) {
    definition.set = {
        .request = {.format = "w"},
        .response = {.format = nullptr},
        .handler = dmx_dynamic_channel_set_handler,
    };
  } else {
    definition.set = {
        .request = {.format = nullptr},
        .response = {.format = nullptr},
        .handler = nullptr,
    };
  }

  definition.pdl_size = sizeof(uint16_t);
  definition.max_value = max_value;
  definition.min_value = min_value;
  definition.default_value = default_value;
  definition.units = RDM_UNITS_NONE;
  definition.prefix = RDM_PREFIX_NONE;
  definition.description = description;

  return definition;
}

void DMXComponent::setup_rdm_() {
  const size_t registered_count = this->rdm_channels_.size();
  const size_t count = registered_count > RDM_MAX_CHANNELS ? RDM_MAX_CHANNELS : registered_count;

  if (registered_count > count) {
    ESP_LOGW(TAG, "RDM: limiting registered channels from %u to %u", static_cast<unsigned>(registered_count),
             static_cast<unsigned>(count));
  }

  // Build all descriptions first so their pointers remain stable.
  for (size_t i = 0; i < count; i++) {
    const auto &channel = this->rdm_channels_[i];

    this->rdm_descriptions_.push_back({});
    auto &description = this->rdm_descriptions_[i];

#ifdef USE_SENSOR
    if (channel.sensor_entity != nullptr) {
      char name_buf[ENTITY_NAME_BUF_SIZE];
      const StringRef name = channel.sensor_entity->get_name_to(name_buf);

      snprintf(description.data(), description.size(), "ESPHome RX sensor: %.*s", static_cast<int>(name.size()),
               name.c_str());
    } else
#endif
    {
      snprintf(description.data(), description.size(), "ESPHome RX channel %u", static_cast<unsigned>(i + 1));
    }

    description.back() = '\0';
  }

  // Create one parameter definition for every registered RX channel.
  for (size_t i = 0; i < count; i++) {
    const auto &channel = this->rdm_channels_[i];

    uint16_t min_value = 1;
    uint16_t max_value = 512;
    uint16_t default_value = 1;

#if defined(USE_SENSOR) && defined(USE_NUMBER)
    if (channel.type == RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC) {
      RdmAddressRange range{};

      if (get_number_address_range(channel.number_entity, range)) {
        min_value = range.min;
        max_value = range.max;
        default_value = std::clamp(channel.dmx_address, min_value, max_value);
      }
    }
#endif

    this->rdm_definitions_.push_back(
        make_channel_definition(channel.type, this->rdm_descriptions_[i].data(), min_value, max_value, default_value));
  }

  if (!rdm_definition_set(this->dmx_port_, RDM_SUB_DEVICE_ROOT, RDM_PID_SUPPORTED_PARAMETERS,
                          &RDM_SUPPORTED_PARAMETERS_DEFINITION)) {
    ESP_LOGE(TAG, "RDM: failed to configure root SUPPORTED_PARAMETERS handler");
  }

  this->register_rdm_channels_();

  // Synchronize any Number states that became available during setup.
  this->sync_numbers_to_rdm_();

  if (count == 0) {
    ESP_LOGD(TAG, "RDM enabled; no RX sensor channels registered");
  }
}

void DMXComponent::register_rdm_channels_() {
  const size_t registered_count = this->rdm_channels_.size();
  const size_t count = registered_count > RDM_MAX_CHANNELS ? RDM_MAX_CHANNELS : registered_count;

  for (size_t i = 0; i < count; i++) {
    auto &channel = this->rdm_channels_[i];
    channel.sub_device = static_cast<uint16_t>(i + 1);
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_DEFINITION_REGISTERED) != 0) {
      continue;
    }

    if (channel.dmx_address < 1 || channel.dmx_address > 512) {
      channel.dmx_address = 1;
    }

#if defined(USE_SENSOR) && defined(USE_NUMBER)
    if (channel.type == RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC) {
      RdmAddressRange range{};
      if (!get_number_address_range(channel.number_entity, range)) {
        continue;
      }

      channel.dmx_address = std::clamp(channel.dmx_address, range.min, range.max);
      auto &definition = this->rdm_definitions_[i];
      definition.min_value = range.min;
      definition.max_value = range.max;
      definition.default_value = channel.dmx_address;
    }
#endif

    const rdm_pid_t pid = static_cast<rdm_pid_t>(RDM_CHANNEL_PID_BASE + i);
    const int parameter_type =
        channel.type == RdmChannelType::RDM_CHANNEL_TYPE_FIXED ? DMX_PARAMETER_TYPE_STATIC : DMX_PARAMETER_TYPE_DYNAMIC;
    const char *channel_type = channel.type == RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC ? LOG_STR_LITERAL("dynamic")
                                                                                        : LOG_STR_LITERAL("fixed");

    if ((channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADDED) == 0) {
      if (!dmx_parameter_add(this->dmx_port_, channel.sub_device, pid, parameter_type, &channel.dmx_address,
                             sizeof(channel.dmx_address))) {
        if ((channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED) == 0) {
          ESP_LOGW(TAG, "RDM: failed to add %s channel %u (PID 0x%04X)", channel_type, static_cast<unsigned>(i + 1),
                   static_cast<unsigned>(pid));
          channel.rdm_registration_flags |= RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED;
        }
        continue;
      }

      channel.rdm_registration_flags |= RDM_REGISTRATION_PARAMETER_ADDED;
    }

    if ((channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED) != 0) {
      ESP_LOGI(TAG, "RDM: parameter registration recovered for %s channel %u", channel_type,
               static_cast<unsigned>(i + 1));
      channel.rdm_registration_flags &= ~RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED;
    }

    // Each subdevice needs its own SUPPORTED_PARAMETERS entry so the library
    // dispatches its GET to the common-list handler below.
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADDED) == 0) {
      if (!dmx_parameter_add(this->dmx_port_, channel.sub_device, RDM_PID_SUPPORTED_PARAMETERS,
                             DMX_PARAMETER_TYPE_NULL, nullptr, 0)) {
        if ((channel.rdm_registration_flags & RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADD_ERROR_LOGGED) == 0) {
          ESP_LOGW(TAG, "RDM: failed to add SUPPORTED_PARAMETERS to subdevice %u", channel.sub_device);
          channel.rdm_registration_flags |= RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADD_ERROR_LOGGED;
        }
        continue;
      }
      channel.rdm_registration_flags |= RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADDED;
    }
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINED) == 0) {
      if (!rdm_definition_set(this->dmx_port_, channel.sub_device, RDM_PID_SUPPORTED_PARAMETERS,
                              &RDM_SUPPORTED_PARAMETERS_DEFINITION)) {
        if ((channel.rdm_registration_flags & RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINE_ERROR_LOGGED) == 0) {
          ESP_LOGW(TAG, "RDM: failed to define SUPPORTED_PARAMETERS on subdevice %u", channel.sub_device);
          channel.rdm_registration_flags |= RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINE_ERROR_LOGGED;
        }
        continue;
      }
      channel.rdm_registration_flags |= RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINED;
    }
    channel.rdm_registration_flags &= ~(RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADD_ERROR_LOGGED |
                                        RDM_REGISTRATION_SUBDEVICE_SUPPORTED_DEFINE_ERROR_LOGGED);

    if (!rdm_definition_set(this->dmx_port_, channel.sub_device, pid, &this->rdm_definitions_[i])) {
      if ((channel.rdm_registration_flags & RDM_REGISTRATION_DEFINITION_SET_ERROR_LOGGED) == 0) {
        ESP_LOGW(TAG, "RDM: failed to define %s channel %u (PID 0x%04X)", channel_type, static_cast<unsigned>(i + 1),
                 static_cast<unsigned>(pid));
        channel.rdm_registration_flags |= RDM_REGISTRATION_DEFINITION_SET_ERROR_LOGGED;
      }
      continue;
    }

    // Root entries are dispatch prototypes for ALL_CALL SET and allow the
    // root-only PARAMETER_DESCRIPTION handler to find each channel definition.
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_ROOT_PARAMETER_ADDED) == 0) {
      if (!dmx_parameter_add(this->dmx_port_, RDM_SUB_DEVICE_ROOT, pid, DMX_PARAMETER_TYPE_NULL, nullptr, 0)) {
        if ((channel.rdm_registration_flags & RDM_REGISTRATION_ROOT_PARAMETER_ADD_ERROR_LOGGED) == 0) {
          ESP_LOGW(TAG, "RDM: failed to add root prototype for channel %u (PID 0x%04X)",
                   static_cast<unsigned>(i + 1), static_cast<unsigned>(pid));
          channel.rdm_registration_flags |= RDM_REGISTRATION_ROOT_PARAMETER_ADD_ERROR_LOGGED;
        }
        continue;
      }
      channel.rdm_registration_flags |= RDM_REGISTRATION_ROOT_PARAMETER_ADDED;
    }
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_ROOT_DEFINITION_SET) == 0) {
      if (!rdm_definition_set(this->dmx_port_, RDM_SUB_DEVICE_ROOT, pid, &this->rdm_definitions_[i])) {
        if ((channel.rdm_registration_flags & RDM_REGISTRATION_ROOT_DEFINITION_ERROR_LOGGED) == 0) {
          ESP_LOGW(TAG, "RDM: failed to define root prototype for channel %u (PID 0x%04X)",
                   static_cast<unsigned>(i + 1), static_cast<unsigned>(pid));
          channel.rdm_registration_flags |= RDM_REGISTRATION_ROOT_DEFINITION_ERROR_LOGGED;
        }
        continue;
      }
      channel.rdm_registration_flags |= RDM_REGISTRATION_ROOT_DEFINITION_SET;
    }
    channel.rdm_registration_flags &=
        ~(RDM_REGISTRATION_ROOT_PARAMETER_ADD_ERROR_LOGGED | RDM_REGISTRATION_ROOT_DEFINITION_ERROR_LOGGED);

    channel.rdm_registration_flags |= RDM_REGISTRATION_DEFINITION_REGISTERED;
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_DEFINITION_SET_ERROR_LOGGED) != 0) {
      ESP_LOGI(TAG, "RDM: definition registration recovered for %s channel %u", channel_type,
               static_cast<unsigned>(i + 1));
      channel.rdm_registration_flags &= ~RDM_REGISTRATION_DEFINITION_SET_ERROR_LOGGED;
    }

    ESP_LOGI(TAG, "RDM: channel %u registered, PID 0x%04X, DMX address %u, type %s", static_cast<unsigned>(i + 1),
             static_cast<unsigned>(pid), channel.dmx_address, channel_type);
  }

  // Successful registration is permanent for the lifetime of this component.
  // Do not acquire the RDM mutex every loop merely to inspect completed entries.
  this->rdm_registration_complete_ = true;
  for (size_t i = 0; i < count; i++) {
    if ((this->rdm_channels_[i].rdm_registration_flags & RDM_REGISTRATION_DEFINITION_REGISTERED) == 0) {
      this->rdm_registration_complete_ = false;
      break;
    }
  }
}

#endif  // ESPHOME_DMX_HAS_RDM

// Only a notification: do not access the component or driver from the ISR.
void IRAM_ATTR DMXComponent::rx_ready_isr_(dmx_port_t port, void *context, BaseType_t *task_awoken) {
  (void) port;
  (void) context;
  App.wake_loop_isrsafe(task_awoken);
}

void DMXComponent::register_rx_callback_() {
  if (!this->rx_callback_registered_) {
    // Registration may fail if the UART ISR is active. Retry on the next
    // normal loop iteration, never spin. The loop drains queued frames even
    // before registration succeeds; no initial READY frame is stranded.
    this->rx_callback_registered_ = dmx_set_rx_ready_callback(this->dmx_port_, rx_ready_isr_, nullptr);
    if (this->rx_callback_registered_)
      App.wake_loop_threadsafe();
  }
}

bool DMXComponent::drain_rx_(std::bitset<513> &updated_channels) {
  // More than the three pool slots allows a concurrent refill, but bounds
  // work before other ESPHome components get their turn.
  static constexpr unsigned RX_DRAIN_BUDGET = 4;
  size_t updated_size = 0;
  bool new_frame = false;
  unsigned drained = 0;
  for (; drained < RX_DRAIN_BUDGET; ++drained) {
    dmx_packet_t packet{};
    const size_t size = dmx_receive_dmx(this->dmx_port_, &packet, DMX_PACKET_SIZE, 0);
    if (size == 0)
      break;
    if (packet.err != DMX_OK) {
      if (!this->rx_packet_error_logged_) {
        ESP_LOGW(TAG, "DMX error: %d", static_cast<int>(packet.err));
        this->rx_packet_error_logged_ = true;
      }
      continue;
    }
    this->rx_packet_error_logged_ = false;
    if (packet.sc != 0 || size > DMX_PACKET_SIZE || packet.size != static_cast<int>(size))
      continue;

    // dmx_receive_dmx releases the pool slot and makes a private snapshot.
    // Only this loop consumes DMX; RDM cannot replace the DMX snapshot.
    // Read exactly this frame's bytes, preserving unreceived trailing slots.
    if (dmx_read(this->dmx_port_, this->rx_data_, size) != size) {
      ESP_LOGW(TAG, "Incomplete DMX snapshot read");
      continue;
    }
    new_frame = true;
    this->last_rx_ms_ = millis();
    this->rx_timeout_triggered_ = false;
    updated_size = std::max(updated_size, size);
  }
  // A short frame following a longer one must not clear the longer frame's
  // trailing slots. Each slot is published at most once per loop batch.
  for (size_t channel = 1; channel < updated_size; ++channel)
    updated_channels.set(channel);
  this->received_channels_ |= updated_channels;

  if (drained == RX_DRAIN_BUDGET)
    App.wake_loop_threadsafe();
  return new_frame;
}

#ifdef ESPHOME_DMX_HAS_RDM
void DMXComponent::rdm_task_(void *arg) {
  auto *component = static_cast<DMXComponent *>(arg);
  while (true) {
    // Request ownership and the private RDM snapshot belong to this task.
    if (!rdm_receive_request(component->dmx_port_, portMAX_DELAY)) {
      // Exceptional failure/disabled driver only; normal reception blocks.
      vTaskDelay(1);
      continue;
    }
    if (xSemaphoreTake(component->rdm_mutex_, portMAX_DELAY) == pdTRUE) {
      rdm_send_response(component->dmx_port_);
      component->rdm_update_pending_.store(true, std::memory_order_release);
      xSemaphoreGive(component->rdm_mutex_);
      App.wake_loop_threadsafe();
    }
  }
}
#endif

#ifdef ESPHOME_DMX_HAS_RDM

void DMXComponent::sync_rdm_to_numbers_() {
#if defined(USE_SENSOR) && defined(USE_NUMBER)
  const size_t count = this->rdm_channels_.size() > RDM_MAX_CHANNELS ? RDM_MAX_CHANNELS : this->rdm_channels_.size();

  for (size_t i = 0; i < count; i++) {
    auto &channel = this->rdm_channels_[i];

    if (channel.type != RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC || channel.number_entity == nullptr) {
      continue;
    }
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_DEFINITION_REGISTERED) == 0) {
      continue;
    }

    RdmAddressRange range{};
    if (!get_number_address_range(channel.number_entity, range)) {
      continue;
    }

    const rdm_pid_t pid = static_cast<rdm_pid_t>(RDM_CHANNEL_PID_BASE + i);

    uint16_t address = 0;

    if (xSemaphoreTake(this->rdm_mutex_, 0) != pdTRUE) {
      this->rdm_update_pending_.store(true, std::memory_order_release);
      return;
    }
    const size_t copied = dmx_parameter_copy(this->dmx_port_, channel.sub_device, pid, &address, sizeof(address));
    xSemaphoreGive(this->rdm_mutex_);
    if (copied != sizeof(address)) {
      this->rdm_update_pending_.store(true, std::memory_order_release);
      continue;
    }

    // Do not pass an address to NumberCall that its traits do not allow.
    if (address < range.min || address > range.max || channel.dmx_address == address) {
      continue;
    }

    // Remember the requested address until the Number entity confirms it.
    if (!channel.rdm_confirmation_pending) {
      channel.previous_rdm_address = channel.dmx_address;
    }
    channel.pending_rdm_address = address;
    channel.rdm_confirmation_pending = true;
    channel.rdm_confirmation_started = App.get_loop_component_start_time();

    channel.dmx_address = address;
    channel.number_entity->make_call().set_value(address).perform();
  }
#endif
}

void DMXComponent::sync_numbers_to_rdm_() {
#if defined(USE_SENSOR) && defined(USE_NUMBER)
  const size_t count = this->rdm_channels_.size() > RDM_MAX_CHANNELS ? RDM_MAX_CHANNELS : this->rdm_channels_.size();

  for (size_t i = 0; i < count; i++) {
    auto &channel = this->rdm_channels_[i];

    if (channel.type != RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC || channel.number_entity == nullptr) {
      continue;
    }
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_DEFINITION_REGISTERED) == 0) {
      continue;
    }

    RdmAddressRange range{};
    if (!get_number_address_range(channel.number_entity, range)) {
      continue;
    }

    const rdm_pid_t pid = static_cast<rdm_pid_t>(RDM_CHANNEL_PID_BASE + i);

    const float state = channel.number_entity->state;
    const bool number_state_valid = channel.number_entity->has_state() && std::isfinite(state) && state >= range.min &&
                                    state <= range.max && std::floor(state) == state;
    uint16_t address = number_state_valid ? static_cast<uint16_t>(state) : 0;

    // The responder task signals rdm_update_pending_ for every handled request.
    // Unchanged Number states need no driver read or mutex acquisition. Always
    // process an outstanding RDM confirmation, including its timeout/rollback.
    if (!channel.rdm_confirmation_pending &&
        (!number_state_valid || (channel.number_state_initialized && channel.last_number_address == address &&
                                 channel.dmx_address == address))) {
      continue;
    }

    if (xSemaphoreTake(this->rdm_mutex_, 0) != pdTRUE) {
      return;
    }
    uint16_t rdm_address = 0;
    if (dmx_parameter_copy(this->dmx_port_, channel.sub_device, pid, &rdm_address, sizeof(rdm_address)) !=
        sizeof(rdm_address)) {
      xSemaphoreGive(this->rdm_mutex_);
      continue;
    }
    if (rdm_address != channel.dmx_address) {
      xSemaphoreGive(this->rdm_mutex_);
      this->rdm_update_pending_.store(true, std::memory_order_release);
      continue;
    }

    bool confirmation_timed_out = false;
    // An RDM SET is pending until the Number reports the requested address.
    // Do not overwrite the pending RDM address with an old or intermediate Number state.
    if (channel.rdm_confirmation_pending) {
      if (number_state_valid && address == channel.pending_rdm_address) {
        // The Number confirmed the RDM address.
        channel.rdm_confirmation_pending = false;
      } else if (App.get_loop_component_start_time() - channel.rdm_confirmation_started >= 2000) {
        confirmation_timed_out = true;
        if (!number_state_valid) {
          address = channel.previous_rdm_address;
        }
      } else {
        xSemaphoreGive(this->rdm_mutex_);
        continue;
      }
    }

    if (!number_state_valid && address == 0) {
      xSemaphoreGive(this->rdm_mutex_);
      continue;
    }

    const bool number_state_changed = !channel.number_state_initialized || channel.last_number_address != address;
    if (!confirmation_timed_out && !number_state_changed && rdm_address == address) {
      // No Number state change and no pending confirmation to process.
      xSemaphoreGive(this->rdm_mutex_);
      continue;
    }

    // Only commit Number state after the RDM value matches or its write succeeds.
    if (rdm_address != address &&
        dmx_parameter_set(this->dmx_port_, channel.sub_device, pid, &address, sizeof(address)) != sizeof(address)) {
      xSemaphoreGive(this->rdm_mutex_);
      continue;
    }

    channel.dmx_address = address;
    if (confirmation_timed_out) {
      ESP_LOGW(TAG, "RDM: Number did not confirm channel %u within 2 seconds", channel.pending_rdm_address);
      channel.rdm_confirmation_pending = false;
    }
    if (number_state_valid) {
      channel.number_state_initialized = true;
      channel.last_number_address = address;
    }
    xSemaphoreGive(this->rdm_mutex_);
  }
#endif  // USE_SENSOR && USE_NUMBER
}
#endif  // ESPHOME_DMX_HAS_RDM

void DMXComponent::setup() {
  this->dmx_port_ = static_cast<dmx_port_t>(this->uart_num_);

  this->rx_data_[0] = 0;
  this->tx_data_[0] = 0;

#ifdef USE_ESP32
  if (this->uart_num_ < 0 || this->uart_num_ >= SOC_UART_NUM) {
    ESP_LOGE(TAG, "Invalid UART number %d; available UARTs are 0-%d", this->uart_num_, SOC_UART_NUM - 1);
    this->mark_failed();
    return;
  }

  if (uart_is_driver_installed(static_cast<uart_port_t>(this->uart_num_))) {
    ESP_LOGE(TAG, "UART%d is already in use. Check logger and UART configuration.", this->uart_num_);
    this->mark_failed();
    return;
  }
#endif

  dmx_config_t config = DMX_CONFIG_DEFAULT;
  // Apply the YAML RDM choice before the driver enables UART interrupts.
  config.rx_dmx_only = true;

#ifdef ESPHOME_DMX_HAS_RDM
  if (this->mode_ == DMXMode::DMX_MODE_RX && this->rdm_enabled_) {
    config.rx_dmx_only = false;
    config.root_device_parameter_count = RDM_ROOT_DEVICE_PARAMETER_CAPACITY;
    config.product_category = RDM_PRODUCT_CATEGORY_DATA;
    config.sub_device_parameter_count = RDM_SUB_DEVICE_PARAMETER_CAPACITY;
  }
#endif

  if (!dmx_driver_install(this->dmx_port_, &config, nullptr, 0)) {
    ESP_LOGE(TAG, "Failed to install DMX driver on UART%d", this->uart_num_);
    this->mark_failed();
    return;
  }

  if (!dmx_set_pin(this->dmx_port_, this->tx_pin_, this->rx_pin_, this->rts_pin_)) {
    ESP_LOGE(TAG, "Failed to configure DMX pins on UART%d", this->uart_num_);
    dmx_driver_delete(this->dmx_port_);
    this->mark_failed();
    return;
  }

  ESP_LOGI(TAG, "DMX started on UART%d (TX=%d RX=%d RTS=%d)", this->uart_num_, this->tx_pin_, this->rx_pin_,
           this->rts_pin_);

  if (this->mode_ == DMXMode::DMX_MODE_RX) {
    this->last_rx_ms_ = millis();
    this->rx_timeout_triggered_ = false;

#ifdef ESPHOME_DMX_HAS_RDM
    if (this->rdm_enabled_) {
      this->rdm_mutex_ = xSemaphoreCreateMutex();
      if (this->rdm_mutex_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create RDM mutex");
        dmx_driver_delete(this->dmx_port_);
        this->mark_failed();
        return;
      }
      this->setup_rdm_();
      if (xTaskCreate(rdm_task_, "rdm_rx", 4096, this, tskIDLE_PRIORITY + 2, &this->rdm_task_handle_) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create RDM responder task");
        vSemaphoreDelete(this->rdm_mutex_);
        this->rdm_mutex_ = nullptr;
        dmx_driver_delete(this->dmx_port_);
        this->mark_failed();
        return;
      }
    }
#endif
#if defined(USE_SENSOR) && defined(USE_NUMBER)
    for (auto &ds : this->dynamic_sensors_) {
      if (ds.channel_number != nullptr) {
        ds.channel_number->add_on_state_callback([this](float) {
          this->rx_selection_pending_.store(true, std::memory_order_release);
          App.wake_loop_threadsafe();
        });
      }
    }
#endif
    // No failure-prone resource allocation follows callback registration.
    // An in-flight ISR can delay registration, but cannot lose queued data.
    this->register_rx_callback_();
    App.wake_loop_threadsafe();
  }

  // Automatically enable DMX transmission in TX mode.
  if (this->mode_ == DMXMode::DMX_MODE_TX) {
    ESP_LOGI(TAG, "DMX transmitter enabled");
  }

#ifdef USE_DMX_TX_NUMBER_PUBLISHER
  if (this->tx_number_publisher_ != nullptr)
    this->tx_number_publisher_(this->tx_data_);
#endif
}

void DMXComponent::loop() {
  const uint32_t now = App.get_loop_component_start_time();

  // RX mode: receive DMX.
  if (this->mode_ == DMXMode::DMX_MODE_RX) {
    this->register_rx_callback_();
    std::bitset<513> updated_channels;
    bool new_frame = this->drain_rx_(updated_channels);

#ifdef ESPHOME_DMX_HAS_RDM
    if (this->rdm_enabled_) {
      if (!this->rdm_registration_complete_ && xSemaphoreTake(this->rdm_mutex_, 0) == pdTRUE) {
        this->register_rdm_channels_();
        xSemaphoreGive(this->rdm_mutex_);
      }

      // Apply RDM address changes received from the controller before publishing sensors.
      if (this->rdm_update_pending_.exchange(false, std::memory_order_acq_rel)) {
        this->sync_rdm_to_numbers_();
      }

      // Apply changes made through ESPHome Number entities.
      this->sync_numbers_to_rdm_();
    }
#endif

    // A frame may have arrived after the first drain, during RDM synchronization.
    // Only at a timeout boundary, do one additional bounded, zero-wait drain.
    // The second bounded drain narrows the race window; a later arrival is
    // handled by the next ISR-triggered loop. No additional polling task.
    if (this->timeout_ms_ > 0 && !this->rx_timeout_triggered_ && !new_frame &&
        millis() - this->last_rx_ms_ >= this->timeout_ms_) {
      new_frame = this->drain_rx_(updated_channels);
      if (!new_frame) {
        this->rx_timeout_triggered_ = true;
        this->publish_timeout_();
      }
    }

#ifdef USE_SENSOR
    bool publish = new_frame;
#ifdef USE_NUMBER
    const bool selection_changed = this->rx_selection_pending_.exchange(false, std::memory_order_acq_rel);
    // Re-evaluate the selected channel from the existing snapshot, without
    // republishing static channels or clearing a DMX-loss indication.
    publish |= selection_changed && !this->rx_timeout_triggered_ && this->received_channels_.any();
#endif
    if (publish)
      this->publish_inputs_(updated_channels);
#endif

    return;
  }

  // TX mode: ESPHome is the DMX controller.
  if (this->mode_ == DMXMode::DMX_MODE_TX) {
    if (now - this->last_tx_ms_ >= this->tx_interval_ms_) {
      this->send_universe_();
    }
  }
}

#ifdef USE_SENSOR
void DMXComponent::publish_inputs_(const std::bitset<513> &updated_channels) {
  // Fixed RX channels.
  for (auto &cs : this->static_sensors_) {
    if (cs.channel < 1 || cs.channel > 512) {
      continue;
    }

    // Only publish when this channel was updated.
    if (!updated_channels.test(cs.channel)) {
      continue;
    }

    const float value = static_cast<float>(this->rx_data_[cs.channel]);
    cs.sensor->publish_state(value);
  }

#ifdef USE_NUMBER
  // Dynamic RX channels.
  for (auto &ds : this->dynamic_sensors_) {
    auto no_channel = [&ds]() {
      if (!std::isnan(ds.sensor->get_raw_state())) {
        ds.sensor->publish_state(NAN);
      }
    };

    if (ds.channel_number == nullptr || !ds.channel_number->has_state()) {
      ds.last_channel = 0;
      no_channel();
      continue;
    }

    const float channel_value = ds.channel_number->state;

    if (!std::isfinite(channel_value) || channel_value < 1.0f || channel_value > 512.0f) {
      ds.last_channel = 0;
      no_channel();
      continue;
    }

    const uint16_t channel = static_cast<uint16_t>(channel_value);

    if (static_cast<float>(channel) != channel_value) {
      ds.last_channel = 0;
      no_channel();
      continue;
    }

    // Detect a change in the selected channel.
    if (channel != ds.last_channel) {
      ds.last_channel = channel;

      // The selected channel has never been received.
      if (!this->received_channels_.test(channel)) {
        no_channel();
        continue;
      }

      // Use the last received value, even if it was not updated
      // in the current loop iteration.
      const float value = static_cast<float>(this->rx_data_[channel]);
      ds.sensor->publish_state(value);
      continue;
    }

    // Same channel: publish only when it was updated.
    if (!updated_channels.test(channel)) {
      continue;
    }

    const float value = static_cast<float>(this->rx_data_[channel]);
    ds.sensor->publish_state(value);
  }
#endif  // USE_NUMBER
}
#endif  // USE_SENSOR

void DMXComponent::publish_timeout_() {
  // On timeout, sensors publish -1 to indicate loss of DMX signal.
  // Valid DMX channel values are 0..255.
#ifdef USE_SENSOR
  this->received_channels_.reset();

  for (auto &cs : this->static_sensors_) {
    cs.sensor->publish_state(-1);
  }

#ifdef USE_NUMBER
  for (auto &ds : this->dynamic_sensors_) {
    ds.sensor->publish_state(-1);
  }
#endif
#endif

  ESP_LOGW(TAG, "DMX input timeout");
}

void DMXComponent::send_universe_() {
  // Don't overwrite the driver buffer while a frame is still going out.
  if (!dmx_wait_sent(this->dmx_port_, 0)) {
    return;
  }

  const size_t written = dmx_write(this->dmx_port_, this->tx_data_, DMX_PACKET_SIZE);

  if (written != DMX_PACKET_SIZE) {
    ESP_LOGW(TAG, "DMX write incomplete: %u / %u", static_cast<unsigned>(written),
             static_cast<unsigned>(DMX_PACKET_SIZE));
    return;
  }

  const size_t sent = dmx_send_num(this->dmx_port_, DMX_PACKET_SIZE);

  if (sent != DMX_PACKET_SIZE) {
    ESP_LOGW(TAG, "DMX send incomplete: %u / %u", static_cast<unsigned>(sent), static_cast<unsigned>(DMX_PACKET_SIZE));
    return;
  }

  this->last_tx_ms_ = App.get_loop_component_start_time();
}

uint8_t DMXComponent::get_rx_channel(uint16_t channel) const {
  if (channel < 1 || channel > 512) {
    return 0;
  }

  return this->rx_data_[channel];
}

uint8_t DMXComponent::get_tx_channel(uint16_t channel) const {
  if (channel < 1 || channel > 512) {
    return 0;
  }

  return this->tx_data_[channel];
}

void DMXComponent::set_slot(uint16_t channel, uint8_t value) { this->set_slots(channel, &value, 1); }

void DMXComponent::set_slot_level(uint16_t channel, float level) {
  if (std::isnan(level) || level < 0.0f) {
    level = 0.0f;
  } else if (level > 1.0f) {
    level = 1.0f;
  }

  this->set_slot(channel, static_cast<uint8_t>(std::lroundf(level * 255.0f)));
}

void DMXComponent::set_slots(uint16_t first_channel, const uint8_t *values, size_t count) {
  if (values == nullptr || count == 0 || first_channel < 1 || first_channel > 512) {
    return;
  }

  // Avoid writing beyond channel 512.
  // Invalid ranges are ignored as a whole.
  if (count > (513U - static_cast<size_t>(first_channel))) {
    return;
  }

  for (size_t i = 0; i < count; i++) {
    const size_t index = static_cast<size_t>(first_channel) + i;
    this->tx_data_[index] = values[i];
  }
}

void DMXComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "DMX Hub:");
  ESP_LOGCONFIG(TAG, "  UART: %d", this->uart_num_);
  ESP_LOGCONFIG(TAG, "  Mode: %s", this->mode_ == DMXMode::DMX_MODE_RX ? LOG_STR_LITERAL("RX") : LOG_STR_LITERAL("TX"));
  ESP_LOGCONFIG(TAG, "  TX Pin: GPIO%d", this->tx_pin_);
  ESP_LOGCONFIG(TAG, "  RX Pin: GPIO%d", this->rx_pin_);

  if (this->rts_pin_ >= 0) {
    ESP_LOGCONFIG(TAG, "  RTS Pin: GPIO%d", this->rts_pin_);
  }

  if (this->timeout_ms_ > 0) {
    ESP_LOGCONFIG(TAG, "  Timeout: %u ms", static_cast<unsigned>(this->timeout_ms_));
  }

  if (this->mode_ == DMXMode::DMX_MODE_TX) {
    ESP_LOGCONFIG(TAG, "  TX interval: %u ms", static_cast<unsigned>(this->tx_interval_ms_));
  }
#ifdef ESPHOME_DMX_HAS_RDM
  if (this->mode_ == DMXMode::DMX_MODE_RX) {
    ESP_LOGCONFIG(TAG, "  RDM: %s", this->rdm_enabled_ ? LOG_STR_LITERAL("enabled") : LOG_STR_LITERAL("disabled"));

    if (this->rdm_enabled_) {
      ESP_LOGCONFIG(TAG, "  RDM channels: %u", static_cast<unsigned>(this->rdm_channels_.size()));
    }
  }
#endif
}

}  // namespace esphome::dmx
