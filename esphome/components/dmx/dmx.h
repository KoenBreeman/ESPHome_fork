#pragma once
#include <array>
#include <atomic>
#include <cmath>

#include <cstddef>
#include <cstdint>

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#ifdef USE_ESP32

#include "esphome/components/uart/uart_component_esp_idf.h"

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif

#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif

#include <esp_dmx.h>
#if defined(DMX_HAS_AUTO_TX) && defined(USE_OTA_STATE_LISTENER)
#include "esphome/components/ota/ota_backend.h"
#endif
#include "driver/uart.h"

#ifdef USE_ESP32
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
// FreeRTOS is used only for RDM response processing and the ISR wake signature.
#endif

#if __has_include(<rdm/responder.h>)
#include <rdm/responder.h>
#include "rdm/responder/include/utils.h"
#define ESPHOME_DMX_HAS_RDM
#endif

#ifndef DMX_STATIC_SENSOR_COUNT
static constexpr size_t DMX_STATIC_SENSOR_COUNT = 0;
#endif

#ifndef DMX_DYNAMIC_SENSOR_COUNT
static constexpr size_t DMX_DYNAMIC_SENSOR_COUNT = 0;
#endif

#ifdef USE_DMX_LEGACY_CONTROLLER
#include "dmx_legacy_controller.h"
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#endif

namespace esphome::dmx {

enum class DMXMode : uint8_t {
  DMX_MODE_RX = 0,
  DMX_MODE_TX = 1,
  DMX_MODE_CONTROLLER = 2,
};

#ifdef USE_SENSOR
struct StaticChannelSensor {
  uint16_t channel;
  sensor::Sensor *sensor;
};
#endif

#if defined(USE_SENSOR) && defined(USE_NUMBER)
class DMXComponent;

class DMXChannelNumber final : public number::Number {
 public:
  DMXChannelNumber(DMXComponent *parent, uint16_t initial_channel, bool restore)
      : parent_(parent), channel_(initial_channel), restore_(restore) {}
  uint16_t channel() const { return this->channel_; }

 protected:
  friend class DMXComponent;
  void control(float value) override;
  void restore_channel_();
  void apply_channel_(uint16_t channel);

  DMXComponent *parent_;
  ESPPreferenceObject preference_{};
  uint16_t channel_;
#ifdef ESPHOME_DMX_HAS_RDM
  uint16_t rdm_index_{0};
#endif
  bool restore_;
};

struct DynamicChannelSensor {
  DMXChannelNumber *channel_number;
  sensor::Sensor *sensor;
  uint16_t last_channel{0};
};
#endif

#ifdef ESPHOME_DMX_HAS_RDM
enum class RdmChannelType : uint8_t {
  RDM_CHANNEL_TYPE_FIXED,
  RDM_CHANNEL_TYPE_DYNAMIC,
};

struct RdmChannel {
  RdmChannelType type{RdmChannelType::RDM_CHANNEL_TYPE_FIXED};
  uint16_t dmx_address{1};
  uint16_t sub_device{0};
  uint16_t rdm_registration_flags{0};
#if defined(USE_SENSOR) && defined(USE_NUMBER)
  DMXChannelNumber *number_entity{nullptr};
#endif
#ifdef USE_SENSOR
  sensor::Sensor *sensor_entity{nullptr};
#endif
};
#endif

#ifdef USE_DMX_LEGACY_CONTROLLER
class DMXComponent;
#ifdef USE_NUMBER
class DMXLegacyAddressNumber : public number::Number {
 public:
  void set_parent(DMXComponent *parent) { this->parent_ = parent; }
 protected:
  void control(float value) override;
  DMXComponent *parent_{nullptr};
};
#endif
#ifdef USE_SWITCH
class DMXLegacyIdentifySwitch : public switch_::Switch {
 public:
  void set_parent(DMXComponent *parent) { this->parent_ = parent; }
 protected:
  void write_state(bool state) override;
  DMXComponent *parent_{nullptr};
};
#endif
#endif

class DMXComponent : public Component
#if defined(DMX_HAS_AUTO_TX) && defined(USE_OTA_STATE_LISTENER)
    ,
                     public ota::OTAGlobalStateListener
#endif
{
#if defined(DMX_HAS_AUTO_TX) && defined(USE_OTA_STATE_LISTENER)
  void on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *component) override;
#endif
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void set_autonomous_tx(bool enabled) { this->autonomous_tx_ = enabled; }
#ifdef DMX_HAS_AUTO_TX
  void on_shutdown() override;
  bool teardown() override;
#endif

  void set_tx_pin(int pin) { this->tx_pin_ = pin; }
  void set_rx_pin(int pin) { this->rx_pin_ = pin; }
  void set_rts_pin(int pin) { this->rts_pin_ = pin; }

  void set_uart_num(uint8_t uart_num) {
    this->uart_num_ = uart_num;
    uart::reserve_uart_num(uart_num);
  }

  void set_mode(DMXMode mode) { this->mode_ = mode; }
  void set_tx_interval(uint32_t ms) { this->tx_interval_ms_ = ms; }

  void set_rdm_enabled(bool enabled) { this->rdm_enabled_ = enabled; }
#ifdef USE_DMX_LEGACY_CONTROLLER
  void configure_legacy_controller(uint16_t manufacturer, uint32_t device, uint16_t sd,
                                   uint32_t period, bool address, bool identify) {
    this->legacy_.configure(manufacturer, device, sd, period, address, identify, legacy_publish_, this);
  }
  bool legacy_write(bool identify, uint16_t value) {
    (void) value;
    if (identify) {
#ifdef USE_SWITCH
      return this->legacy_switch_ != nullptr && this->legacy_.write(true, value);
#else
      return false;
#endif
    }
#ifdef USE_NUMBER
    return this->legacy_number_ != nullptr && this->legacy_.write(false, value);
#else
    return false;
#endif
  }
#ifdef USE_SENSOR
  void set_legacy_address_sensor(sensor::Sensor *sensor) { this->legacy_sensor_ = sensor; }
#endif
#ifdef USE_NUMBER
  void set_legacy_address_number(DMXLegacyAddressNumber *number) { this->legacy_number_ = number; }
#endif
#ifdef USE_SWITCH
  void set_legacy_identify_switch(DMXLegacyIdentifySwitch *sw) { this->legacy_switch_ = sw; }
#endif
#endif

  // Received and transmitted universes are deliberately kept separate.
  uint8_t get_rx_channel(uint16_t channel) const;
  uint8_t get_tx_channel(uint16_t channel) const;

  void set_slot(uint16_t channel, uint8_t value);

  // Sets a slot from a float level (0.0..1.0); out-of-range values are clamped, NaN is treated as 0.
  void set_slot_level(uint16_t channel, float level);

  void set_slots(uint16_t first_channel, const uint8_t *values, size_t count);

  void set_rx_timeout(uint32_t timeout) { this->timeout_ms_ = timeout; }

#ifdef USE_SENSOR
  SLOT_LIST_REQUIRES(DMX_STATIC_SENSOR_COUNT)
  void register_channel_sensor(uint16_t channel, sensor::Sensor *sens) {
    this->static_sensors_.push_back({channel, sens});
#ifdef ESPHOME_DMX_HAS_RDM
    RdmChannel binding{};
    binding.type = RdmChannelType::RDM_CHANNEL_TYPE_FIXED;
    binding.dmx_address = channel;
    binding.sensor_entity = sens;
    this->rdm_channels_.push_back(binding);
#endif
  }
#endif

#if defined(USE_SENSOR) && defined(USE_NUMBER)
  SLOT_LIST_REQUIRES(DMX_DYNAMIC_SENSOR_COUNT)

  void register_dynamic_channel_sensor(DMXChannelNumber *channel_number, sensor::Sensor *sens) {
    this->dynamic_sensors_.push_back({channel_number, sens});
#ifdef ESPHOME_DMX_HAS_RDM
    channel_number->rdm_index_ = this->rdm_channels_.size();
    RdmChannel binding{};
    binding.type = RdmChannelType::RDM_CHANNEL_TYPE_DYNAMIC;
    binding.number_entity = channel_number;
    binding.sensor_entity = sens;
    this->rdm_channels_.push_back(binding);
#endif
  }
#endif

#ifdef USE_DMX_TX_NUMBER_PUBLISHER
  HUB_PUBLISHER(tx_number, const uint8_t *)
#endif

 protected:
#if defined(USE_SENSOR) && defined(USE_NUMBER)
  friend class DMXChannelNumber;
  void set_dynamic_channel_(DMXChannelNumber &number, uint16_t address);
#endif
#ifdef USE_SENSOR
  void publish_inputs_(uint16_t updated_prefix);
#endif

#ifdef ESPHOME_DMX_HAS_RDM
  bool setup_rdm_();
  void register_rdm_channels_();
  void apply_rdm_channels_();
#endif

  static void rx_ready_isr(dmx_port_t port, void *context, BaseType_t *task_awoken);
  void register_rx_callback_();
  bool drain_rx_(uint16_t &updated_prefix);

#ifdef ESPHOME_DMX_HAS_RDM
  static void rdm_task(void *arg);
#endif

  void publish_timeout_();
  void send_universe_();

  int tx_pin_{-1};
  int rx_pin_{-1};
  int rts_pin_{-1};
  int uart_num_{1};

  uint32_t last_rx_ms_{0};

  // Timeout disabled by default.
  uint32_t timeout_ms_{0};
  bool rx_timeout_triggered_{false};

  dmx_port_t dmx_port_{};

  // Each buffer includes the DMX start code at index 0.
  // DMX channel 1 is at index 1.
  uint8_t rx_data_[DMX_PACKET_SIZE]{};
  uint8_t tx_data_[DMX_PACKET_SIZE]{};

  bool autonomous_tx_{false};
#ifdef DMX_HAS_AUTO_TX
  bool auto_running_{false};
  bool tx_stopping_{false};
  bool tx_recovering_{false};
  bool tx_shutdown_{false};
  bool tx_ota_paused_{false};
  bool auto_retry_pending_{false};
  uint32_t auto_retry_since_ms_{0};
  static constexpr uint32_t AUTO_RETRY_INTERVAL_MS = 1000;
#endif
  uint32_t last_tx_ms_{0};

#ifdef USE_DMX_LEGACY_CONTROLLER
  static void legacy_publish_(void *ctx, bool identify, uint16_t value);
  DMXLegacyController legacy_;
#ifdef USE_SENSOR
  sensor::Sensor *legacy_sensor_{nullptr};
#endif
#ifdef USE_NUMBER
  DMXLegacyAddressNumber *legacy_number_{nullptr};
#endif
#ifdef USE_SWITCH
  DMXLegacyIdentifySwitch *legacy_switch_{nullptr};
#endif
#endif
  DMXMode mode_{DMXMode::DMX_MODE_RX};
  uint32_t tx_interval_ms_{25};

#ifdef USE_SENSOR
  [[no_unique_address]] SlotList<StaticChannelSensor, DMX_STATIC_SENSOR_COUNT> static_sensors_;

#ifdef USE_NUMBER
  [[no_unique_address]] SlotList<DynamicChannelSensor, DMX_DYNAMIC_SENSOR_COUNT> dynamic_sensors_;
#endif
#endif

  bool rdm_enabled_{true};

  bool rx_callback_registered_{false};
  bool rx_packet_error_logged_{false};
#if defined(USE_SENSOR) && defined(USE_NUMBER)
  // Number state changes request a loop pass even without a new DMX frame.
  bool rx_selection_pending_{false};
#endif

#ifdef ESPHOME_DMX_HAS_RDM
  [[no_unique_address]] SlotList<RdmChannel, DMX_STATIC_SENSOR_COUNT + DMX_DYNAMIC_SENSOR_COUNT> rdm_channels_{};

  [[no_unique_address]] SlotList<std::array<char, 33>, DMX_STATIC_SENSOR_COUNT + DMX_DYNAMIC_SENSOR_COUNT>
      rdm_descriptions_{};

  [[no_unique_address]] SlotList<rdm_parameter_definition_t, DMX_STATIC_SENSOR_COUNT + DMX_DYNAMIC_SENSOR_COUNT>
      rdm_definitions_{};

  const rdm_parameter_definition_t *rdm_supported_parameters_definition_{nullptr};
  bool rdm_registration_complete_{false};
  SemaphoreHandle_t rdm_mutex_{nullptr};
  TaskHandle_t rdm_task_handle_{nullptr};

  std::atomic_bool rdm_update_pending_{false};
#ifdef DMX_HAS_TRY_SNAPSHOT
  uint64_t applied_version_{0};
  bool applied_version_valid_{false};
#endif
#endif

 private:
  // Tracks which DMX channels have been received since the last timeout.
  // Index 0 is reserved for the DMX start code.
  uint16_t received_prefix_{0};
};

}  // namespace esphome::dmx

#endif  // USE_ESP32
