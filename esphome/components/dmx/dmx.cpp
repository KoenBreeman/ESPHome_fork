
#include "dmx.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"

#include <algorithm>
#include <cmath>
#include <utility>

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
// Each channel needs its PID and SUPPORTED_PARAMETERS; reserve two spare slots.
static constexpr uint32_t RDM_SUB_DEVICE_PARAMETER_CAPACITY = 4;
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

static bool is_channel_pid(rdm_pid_t pid) {
  return pid >= RDM_CHANNEL_PID_BASE && pid < RDM_CHANNEL_PID_BASE + RDM_MAX_CHANNELS;
}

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

bool DMXComponent::setup_rdm_() {
  const size_t registered_count = this->rdm_channels_.size();
  const size_t count = registered_count > RDM_MAX_CHANNELS ? RDM_MAX_CHANNELS : registered_count;

  if (registered_count > count) {
    ESP_LOGW(TAG, "RDM: limiting registered channels from %u to %u", static_cast<unsigned>(registered_count),
             static_cast<unsigned>(count));
  }

  // Keep the installed driver's definition (static lifetime) for both views.
  // Root channel prototypes remain available for PARAMETER_DESCRIPTION and SET to all subdevices.
  this->rdm_supported_parameters_definition_ =
      rdm_definition_get(this->dmx_port_, RDM_SUB_DEVICE_ROOT, RDM_PID_SUPPORTED_PARAMETERS);
  const rdm_pid_t first_pid = count != 0 ? RDM_CHANNEL_PID_BASE : 0;
  const rdm_pid_t last_pid = count != 0 ? static_cast<rdm_pid_t>(RDM_CHANNEL_PID_BASE + count - 1) : 0;
  if (this->rdm_supported_parameters_definition_ == nullptr ||
      this->rdm_supported_parameters_definition_->get.handler == nullptr ||
      !rdm_set_shared_subdevice_pid_range(this->dmx_port_, first_pid, last_pid)) {
    ESP_LOGE(TAG, "RDM: failed to configure shared SUPPORTED_PARAMETERS");
    return false;
  }

  // The index is an optional accelerator; the linked list remains authoritative.
  if (!dmx_sub_device_set_index_capacity(this->dmx_port_, count)) {
    ESP_LOGW(TAG, "RDM: could not allocate subdevice index; using linked list");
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

    this->rdm_definitions_.push_back(
        make_channel_definition(channel.type, this->rdm_descriptions_[i].data(), 1, 512, channel.dmx_address));
  }

  this->register_rdm_channels_();

  if (count == 0) {
    ESP_LOGD(TAG, "RDM enabled; no RX sensor channels registered");
  }
  return true;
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

#if defined(USE_SENSOR) && defined(USE_NUMBER)
    if (channel.number_entity != nullptr && (channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADDED) == 0) {
      channel.dmx_address = channel.number_entity->channel();
      this->rdm_definitions_[i].default_value = channel.dmx_address;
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
#ifdef DMX_HAS_TRY_SNAPSHOT
      this->applied_version_valid_ = false;
      this->rdm_update_pending_.store(true, std::memory_order_release);
      App.wake_loop_threadsafe();
#endif
    }

    if ((channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED) != 0) {
      ESP_LOGI(TAG, "RDM: parameter registration recovered for %s channel %u", channel_type,
               static_cast<unsigned>(i + 1));
      channel.rdm_registration_flags &= ~RDM_REGISTRATION_PARAMETER_ADD_ERROR_LOGGED;
    }

    // Dispatch SUPPORTED_PARAMETERS on each subdevice to the driver's shared-list handler.
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_SUBDEVICE_SUPPORTED_ADDED) == 0) {
      if (!dmx_parameter_add(this->dmx_port_, channel.sub_device, RDM_PID_SUPPORTED_PARAMETERS, DMX_PARAMETER_TYPE_NULL,
                             nullptr, 0)) {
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
                              this->rdm_supported_parameters_definition_)) {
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
          ESP_LOGW(TAG, "RDM: failed to add root prototype for channel %u (PID 0x%04X)", static_cast<unsigned>(i + 1),
                   static_cast<unsigned>(pid));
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
void IRAM_ATTR DMXComponent::rx_ready_isr(dmx_port_t port, void *context, BaseType_t *task_awoken) {
  (void) port;
  (void) context;
  Application::wake_loop_isrsafe(task_awoken);
}

void DMXComponent::register_rx_callback_() {
  if (!this->rx_callback_registered_) {
    // Registration may fail if the UART ISR is active. Retry on the next
    // normal loop iteration, never spin. The loop drains queued frames even
    // before registration succeeds; no initial READY frame is stranded.
    this->rx_callback_registered_ = dmx_set_rx_ready_callback(this->dmx_port_, rx_ready_isr, nullptr);
    if (this->rx_callback_registered_)
      App.wake_loop_threadsafe();
  }
}

bool DMXComponent::drain_rx_(uint16_t &updated_prefix) {
  // More than the three pool slots allows a concurrent refill, but bounds
  // work before other ESPHome components get their turn.
  static constexpr unsigned RX_DRAIN_BUDGET = 4;
  bool new_frame = false;
  unsigned drained = 0;
  for (; drained < RX_DRAIN_BUDGET; ++drained) {
    dmx_packet_t packet{};
#ifdef DMX_HAS_RECEIVE_INTO
    const auto result = dmx_receive_dmx_into(this->dmx_port_, this->rx_data_, DMX_PACKET_SIZE, 0, &packet, 0);
    if (result == DMX_RX_EMPTY)
      break;
    if (result == DMX_RX_FAILED) {
      // A failed release may follow a copy. Never publish those bytes.
      this->received_prefix_ = updated_prefix = 0;
      std::fill_n(this->rx_data_, DMX_PACKET_SIZE, 0);
      if (!this->rx_packet_error_logged_) {
        ESP_LOGE(TAG, "DMX receive failed");
        this->rx_packet_error_logged_ = true;
      }
      return false;
    }
    const size_t size = packet.size;
#else
    const size_t size = dmx_receive_dmx(this->dmx_port_, &packet, DMX_PACKET_SIZE, 0);
    if (size == 0)
      break;
#endif
    if (packet.err != DMX_OK) {
      if (!this->rx_packet_error_logged_) {
        ESP_LOGW(TAG, "DMX error: %d", static_cast<int>(packet.err));
        this->rx_packet_error_logged_ = true;
      }
      continue;
    }
    this->rx_packet_error_logged_ = false;
#ifdef DMX_HAS_RECEIVE_INTO
    if (result != DMX_RX_COPIED || size == 0 || size > DMX_PACKET_SIZE)
      continue;
#else
    if (packet.sc != 0 || size > DMX_PACKET_SIZE || packet.size != static_cast<int>(size))
      continue;

    // dmx_receive_dmx releases the pool slot and makes a private snapshot.
    // Only this loop consumes DMX; RDM cannot replace the DMX snapshot.
    // Read exactly this frame's bytes, preserving unreceived trailing slots.
    if (dmx_read(this->dmx_port_, this->rx_data_, size) != size) {
      ESP_LOGW(TAG, "Incomplete DMX snapshot read");
      continue;
    }
#endif
    new_frame = true;
    this->last_rx_ms_ = millis();
    this->rx_timeout_triggered_ = false;
    updated_prefix = std::max(updated_prefix, static_cast<uint16_t>(size - 1));
  }
  // A short frame following a longer one must not clear the longer frame's
  // trailing slots. Each slot is published at most once per loop batch.
  this->received_prefix_ = std::max(this->received_prefix_, updated_prefix);

  if (drained == RX_DRAIN_BUDGET)
    App.wake_loop_threadsafe();
  return new_frame;
}

#ifdef ESPHOME_DMX_HAS_RDM
void DMXComponent::rdm_task(void *arg) {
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

void DMXComponent::apply_rdm_channels_() {
#if defined(USE_SENSOR) && defined(USE_NUMBER)
#ifdef DMX_HAS_TRY_SNAPSHOT
  auto retry = [this]() {
    this->rdm_update_pending_.store(true, std::memory_order_release);
    App.wake_loop_threadsafe();
  };
  auto snapshot = [this](const dmx_parameter_snapshot_item_t *item, uint64_t &version) {
    if (xSemaphoreTake(this->rdm_mutex_, 0) != pdTRUE)
      return false;
    const bool ok = dmx_parameter_try_snapshot(this->dmx_port_, item, item ? 1 : 0, &version);
    xSemaphoreGive(this->rdm_mutex_);
    return ok;
  };
  uint64_t version;
  if (!snapshot(nullptr, version)) {
    retry();
    return;
  }
  if (this->applied_version_valid_ && this->applied_version_ == version)
    return;
#endif
  for (const auto &sensor : this->dynamic_sensors_) {
    auto &number = *sensor.channel_number;
    const size_t index = number.rdm_index_;
    if (index >= RDM_MAX_CHANNELS)
      continue;

    const auto &channel = this->rdm_channels_[index];
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADDED) == 0)
      continue;

#ifdef DMX_HAS_TRY_SNAPSHOT
    uint16_t address = 0;
    const dmx_parameter_snapshot_item_t item{channel.sub_device, static_cast<rdm_pid_t>(RDM_CHANNEL_PID_BASE + index),
                                             &address, sizeof(address)};
    uint64_t observed;
    if (!snapshot(&item, observed) || observed != version) {
      retry();
      return;
    }
#else
    if (xSemaphoreTake(this->rdm_mutex_, 0) != pdTRUE) {
      this->rdm_update_pending_.store(true, std::memory_order_release);
      return;
    }
    uint16_t address = 0;
    const auto size = dmx_parameter_copy(this->dmx_port_, channel.sub_device, RDM_CHANNEL_PID_BASE + index, &address,
                                         sizeof(address));
    xSemaphoreGive(this->rdm_mutex_);
    if (size != sizeof(address)) {
      this->rdm_update_pending_.store(true, std::memory_order_release);
      continue;
    }
#endif
    if (address >= 1 && address <= 512 && address != number.channel()) {
      number.apply_channel_(address);
    }
  }
#ifdef DMX_HAS_TRY_SNAPSHOT
  // A callback can change a channel already visited. Never cache that newer version.
  uint64_t after;
  if (!snapshot(nullptr, after) || after != version) {
    retry();
    return;
  }
  this->applied_version_ = version;
  this->applied_version_valid_ = true;
#endif
#endif
}
#endif  // ESPHOME_DMX_HAS_RDM

#if defined(USE_SENSOR) && defined(USE_NUMBER)
void DMXChannelNumber::restore_channel_() {
  if (!this->restore_)
    return;
  this->preference_ = this->make_entity_preference<uint16_t>();
  uint16_t stored;
  if (this->preference_.load(&stored) && stored >= 1 && stored <= 512)
    this->channel_ = stored;
}

void DMXChannelNumber::apply_channel_(uint16_t channel) {
  this->channel_ = channel;
  if (this->restore_)
    this->preference_.save(&channel);
  this->parent_->rx_selection_pending_ = true;
  App.wake_loop_threadsafe();
  this->publish_state(channel);
}

void DMXChannelNumber::control(float value) {
  if (std::isfinite(value) && value >= 1 && value <= 512 && std::floor(value) == value)
    this->parent_->set_dynamic_channel_(*this, static_cast<uint16_t>(value));
}

void DMXComponent::set_dynamic_channel_(DMXChannelNumber &number, uint16_t address) {
#ifdef ESPHOME_DMX_HAS_RDM
  const size_t index = number.rdm_index_;
  if (this->rdm_mutex_ != nullptr && index < RDM_MAX_CHANNELS) {
    const auto &channel = this->rdm_channels_[index];
    if ((channel.rdm_registration_flags & RDM_REGISTRATION_PARAMETER_ADDED) != 0) {
      // The responder holds the mutex only while handling one request.
      if (xSemaphoreTake(this->rdm_mutex_, portMAX_DELAY) != pdTRUE)
        return;
      const auto size = dmx_parameter_set(this->dmx_port_, channel.sub_device, RDM_CHANNEL_PID_BASE + index, &address,
                                          sizeof(address));
      xSemaphoreGive(this->rdm_mutex_);
      if (size != sizeof(address)) {
        ESP_LOGW(TAG, "Unable to update RDM channel %u", address);
        return;
      }
    }
  }
#endif
  number.apply_channel_(address);
}
#endif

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

#if defined(USE_SENSOR) && defined(USE_NUMBER)
  for (const auto &sensor : this->dynamic_sensors_)
    sensor.channel_number->restore_channel_();
#endif

  dmx_config_t config = DMX_CONFIG_DEFAULT;
  // Apply the YAML RDM choice before the driver enables UART interrupts.
  config.rx_dmx_only = this->mode_ != DMXMode::DMX_MODE_CONTROLLER;

#ifdef ESPHOME_DMX_HAS_RDM
  if (this->mode_ == DMXMode::DMX_MODE_RX && this->rdm_enabled_) {
    config.rx_dmx_only = false;
    const size_t count = std::min(this->rdm_channels_.size(), RDM_MAX_CHANNELS);
    config.root_device_parameter_count = RDM_BASE_ROOT_PARAMETER_COUNT + count;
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
      if (!this->setup_rdm_()) {
        vSemaphoreDelete(this->rdm_mutex_);
        this->rdm_mutex_ = nullptr;
        dmx_driver_delete(this->dmx_port_);
        this->mark_failed();
        return;
      }
      if (xTaskCreate(rdm_task, "rdm_rx", 4096, this, tskIDLE_PRIORITY + 2, &this->rdm_task_handle_) != pdPASS) {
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
    for (const auto &sensor : this->dynamic_sensors_) {
      if (!sensor.channel_number->has_state())
        sensor.channel_number->publish_state(sensor.channel_number->channel());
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
#if defined(DMX_HAS_AUTO_TX) && defined(USE_OTA_STATE_LISTENER)
    if (this->autonomous_tx_)
      ota::get_global_ota_callback()->add_global_state_listener(this);
#elif !defined(DMX_HAS_AUTO_TX) || defined(USE_OTA)
    if (this->autonomous_tx_) {
      ESP_LOGW(TAG, "Autonomous TX unavailable on this build, using legacy TX");
      this->autonomous_tx_ = false;
    }
#endif
  }

#ifdef USE_DMX_TX_NUMBER_PUBLISHER
  if (this->tx_number_publisher_ != nullptr)
    this->tx_number_publisher_(this->tx_data_);
#endif
}

#ifdef USE_DMX_LEGACY_CONTROLLER
void DMXComponent::legacy_publish_(void *ctx, bool identify, uint16_t value) {
  auto *hub = static_cast<DMXComponent *>(ctx);
  if (identify) {
#ifdef USE_SWITCH
    if (hub->legacy_switch_ != nullptr)
      hub->legacy_switch_->publish_state(value != 0);
#endif
  } else {
#ifdef USE_SENSOR
    if (hub->legacy_sensor_ != nullptr)
      hub->legacy_sensor_->publish_state(value);
#endif
#ifdef USE_NUMBER
    if (hub->legacy_number_ != nullptr)
      hub->legacy_number_->publish_state(value);
#endif
  }
}

#ifdef USE_NUMBER
void DMXLegacyAddressNumber::control(float value) {
  if (!std::isfinite(value) || value < 1 || value > 512 || std::floor(value) != value ||
      this->parent_ == nullptr || !this->parent_->legacy_write(false, static_cast<uint16_t>(value)))
    ESP_LOGW(TAG, "RDM address SET not admitted");
}
#endif
#ifdef USE_SWITCH
void DMXLegacyIdentifySwitch::write_state(bool state) {
  if (this->parent_ == nullptr || !this->parent_->legacy_write(true, state ? 1 : 0))
    ESP_LOGW(TAG, "RDM identify SET not admitted");
}
#endif
#endif

void DMXComponent::loop() {
  const uint32_t now = App.get_loop_component_start_time();

#ifdef USE_DMX_LEGACY_CONTROLLER
  if (this->mode_ == DMXMode::DMX_MODE_CONTROLLER) {
    if (!this->legacy_.fault()) {
      this->legacy_.service(this->dmx_port_, now);
      if (this->legacy_.fault())
        ESP_LOGE(TAG, "RDM maintenance controller stopped; verify remote state and queue before restart");
    }
    return;
  }
#endif

  // RX mode: receive DMX.
  if (this->mode_ == DMXMode::DMX_MODE_RX) {
    this->register_rx_callback_();
    uint16_t updated_prefix = 0;
    bool new_frame = this->drain_rx_(updated_prefix);

#ifdef ESPHOME_DMX_HAS_RDM
    if (this->rdm_enabled_) {
      if (!this->rdm_registration_complete_ && xSemaphoreTake(this->rdm_mutex_, 0) == pdTRUE) {
        this->register_rdm_channels_();
        xSemaphoreGive(this->rdm_mutex_);
      }

      if (this->rdm_update_pending_.exchange(false, std::memory_order_acq_rel))
        this->apply_rdm_channels_();
    }
#endif

    // A frame may have arrived after the first drain, during RDM synchronization.
    // Only at a timeout boundary, do one additional bounded, zero-wait drain.
    // The second bounded drain narrows the race window; a later arrival is
    // handled by the next ISR-triggered loop. No additional polling task.
    if (this->timeout_ms_ > 0 && !this->rx_timeout_triggered_ && !new_frame &&
        millis() - this->last_rx_ms_ >= this->timeout_ms_) {
      new_frame = this->drain_rx_(updated_prefix);
      if (!new_frame) {
        this->rx_timeout_triggered_ = true;
        this->publish_timeout_();
      }
    }

#ifdef USE_SENSOR
    bool publish = new_frame;
#ifdef USE_NUMBER
    const bool selection_changed = std::exchange(this->rx_selection_pending_, false);
    // Re-evaluate the selected channel from the existing snapshot, without
    // republishing static channels or clearing a DMX-loss indication.
    publish |= selection_changed && !this->rx_timeout_triggered_ && this->received_prefix_ != 0;
#endif
    if (publish)
      this->publish_inputs_(updated_prefix);
#endif

    return;
  }

  // TX mode: ESPHome is the DMX controller.
  if (this->mode_ == DMXMode::DMX_MODE_TX) {
#ifdef DMX_HAS_AUTO_TX
    if (this->tx_shutdown_)
      return;

    if (this->tx_ota_paused_) {
      // Retry an incomplete stop without allowing legacy transmission.
      if (this->auto_running_)
        this->teardown();
      return;
    }

    if (this->auto_running_ && !this->tx_stopping_) {
      dmx_auto_status_t status{};
      if (!dmx_auto_status(this->dmx_port_, &status) || status.phase == DMX_AUTO_FAULT ||
          status.phase == DMX_AUTO_STOPPED) {
        ESP_LOGE(TAG, "Autonomous TX fault, requesting recovery");
        this->auto_retry_pending_ = true;
        this->tx_stopping_ = true;
        this->tx_recovering_ = true;
      }
    }

    if (this->tx_stopping_) {
      if (!this->tx_recovering_ || !this->teardown())
        return;

      this->tx_stopping_ = false;
      this->tx_recovering_ = false;
      if (this->auto_retry_pending_)
        this->auto_retry_since_ms_ = now;
    }

    if (this->auto_running_)
      return;
#endif
    if (now - this->last_tx_ms_ >= this->tx_interval_ms_) {
#ifdef DMX_HAS_AUTO_TX
      // The first normal send boundary follows setup and output restoration.
      if (this->autonomous_tx_ &&
          (!this->auto_retry_pending_ || now - this->auto_retry_since_ms_ >= AUTO_RETRY_INTERVAL_MS)) {
        this->auto_running_ =
            dmx_auto_start(this->dmx_port_, this->tx_data_, DMX_PACKET_SIZE, this->tx_interval_ms_, false);
        if (this->auto_running_) {
          if (this->auto_retry_pending_) {
            ESP_LOGI(TAG, "Autonomous TX recovered");
          }
          this->auto_retry_pending_ = false;
          dmx_auto_status_t status{};
          if (dmx_auto_status(this->dmx_port_, &status) && status.clamped) {
            ESP_LOGW(TAG, "Autonomous TX interval adjusted to %u us", static_cast<unsigned>(status.effective_us));
          }
          return;
        }
        ESP_LOGW(TAG, "Autonomous TX start failed, temporarily using legacy TX");
        this->auto_retry_pending_ = true;
        this->auto_retry_since_ms_ = now;
      }
#endif
      this->send_universe_();
    }
  }
}

#ifdef USE_SENSOR
void DMXComponent::publish_inputs_(uint16_t updated_prefix) {
  // Fixed RX channels.
  for (auto &cs : this->static_sensors_) {
    if (cs.channel < 1 || cs.channel > 512) {
      continue;
    }

    // Only publish when this channel was updated.
    if (cs.channel > updated_prefix) {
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

    const uint16_t channel = ds.channel_number->channel();

    // Detect a change in the selected channel.
    if (channel != ds.last_channel) {
      ds.last_channel = channel;

      // The selected channel has never been received.
      if (channel > this->received_prefix_) {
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
    if (channel > updated_prefix) {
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
  this->received_prefix_ = 0;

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
#ifdef DMX_HAS_TX_IS_IDLE
  if (!dmx_tx_is_idle(this->dmx_port_)) {
#else
  if (!dmx_wait_sent(this->dmx_port_, 0)) {
#endif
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
#ifdef DMX_HAS_AUTO_TX
  if (this->auto_running_ && !this->tx_stopping_ && !dmx_auto_update(this->dmx_port_, first_channel, values, count)) {
    ESP_LOGE(TAG, "Autonomous TX update failed, requesting recovery");
    this->auto_retry_pending_ = true;
    this->tx_stopping_ = true;
    this->tx_recovering_ = true;
  }
#endif
}

#ifdef DMX_HAS_AUTO_TX
void DMXComponent::on_shutdown() {
  this->tx_shutdown_ = true;
  this->tx_recovering_ = false;
  this->tx_stopping_ = true;
  if (!this->teardown()) {
    ESP_LOGW(TAG, "Waiting for autonomous TX to stop");
  }
}

bool DMXComponent::teardown() {
  if (this->auto_running_)
    this->auto_running_ = !dmx_auto_stop(this->dmx_port_, pdMS_TO_TICKS(35));
  return !this->auto_running_;
}

#ifdef USE_OTA_STATE_LISTENER
void DMXComponent::on_ota_global_state(ota::OTAState state, float progress, uint8_t error,
                                       ota::OTAComponent *component) {
  if (this->tx_shutdown_)
    return;

  if (state == ota::OTA_STARTED) {
    this->tx_ota_paused_ = true;
    this->tx_stopping_ = true;
    if (!this->teardown()) {
      ESP_LOGW(TAG, "Waiting for autonomous TX to stop");
    }
  } else if ((state == ota::OTA_ABORT || state == ota::OTA_ERROR) && this->tx_ota_paused_) {
    this->tx_ota_paused_ = false;
    this->tx_recovering_ = true;
  }
}
#endif
#endif

void DMXComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "DMX Hub:");
  ESP_LOGCONFIG(TAG, "  UART: %d", this->uart_num_);
  ESP_LOGCONFIG(TAG, "  Mode: %s",
                this->mode_ == DMXMode::DMX_MODE_RX ? LOG_STR_LITERAL("RX") :
                this->mode_ == DMXMode::DMX_MODE_TX ? LOG_STR_LITERAL("TX") : LOG_STR_LITERAL("RDM controller"));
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
