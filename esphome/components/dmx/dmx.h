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
#include "dmx_network_service.h"
#include "dmx_static_controller.h"
#ifdef ESP_DMX_V52_NETWORK_SET
#include "dmx_network_mutation.h"
#include "dmx_network_product.h"
#endif
#ifdef ESP_DMX_V51_OWNER
#include "dmx_controller_owner.h"
#endif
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
#ifdef ESP_DMX_V51_DIAGNOSTICS
#include "dmx/include/parameter.h"
#include "rdm/v51/native_diagnostics.h"
#endif
#ifdef ESP_DMX_V51_STATUS
#include "rdm/v51/native_status.h"
#endif
#ifdef ESP_DMX_V51_PML
#include "rdm/v51/native_pml.h"
#endif
#ifdef ESP_DMX_V51_CONTROLS
#include "rdm/v51/identify_binding.h"
#endif
#ifdef ESP_DMX_V51_CHANNEL
#include "rdm/v51/native_channel.h"
#endif
#endif

#ifndef DMX_STATIC_SENSOR_COUNT
static constexpr size_t DMX_STATIC_SENSOR_COUNT = 0;
#endif

#ifndef DMX_DYNAMIC_SENSOR_COUNT
static constexpr size_t DMX_DYNAMIC_SENSOR_COUNT = 0;
#endif

#ifndef DMX_WORD_SENSOR_COUNT
#define DMX_WORD_SENSOR_COUNT 0
#endif
#if DMX_WORD_SENSOR_COUNT > 0 || defined(USE_DMX_WORD_TX) || defined(USE_DMX_DYNAMIC_WORD_RX)
#include "dmx_word.h"
#endif

namespace esphome::dmx {

enum class DMXMode : uint8_t {
  DMX_MODE_RX = 0,
  DMX_MODE_TX = 1,
};

#ifdef USE_SENSOR
#if DMX_WORD_SENSOR_COUNT > 0
struct WordChannelSensor {
  uint16_t channel;
  sensor::Sensor *sensor;
  WordSample sample;
};
#endif
struct StaticChannelSensor {
  uint16_t channel;
  sensor::Sensor *sensor;
};
#endif

#if defined(USE_SENSOR) && defined(USE_NUMBER)
class DMXComponent;

class DMXChannelNumber final : public number::Number {
 public:
  DMXChannelNumber(DMXComponent *parent, uint16_t initial_channel, bool restore, bool word = false)
      : parent_(parent), channel_(initial_channel), restore_(restore), word_(word) {}
  uint16_t channel() const { return this->channel_; }
  bool word() const { return this->word_; }
  uint16_t max_channel() const { return this->word_ ? 511 : 512; }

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
  bool word_;
};

struct DynamicChannelSensor {
  DMXChannelNumber *channel_number;
  sensor::Sensor *sensor;
  uint16_t last_channel{0};
#ifdef USE_DMX_DYNAMIC_WORD_RX
  SelectedWordSample word_sample{};
#endif
};
#endif

#ifdef ESPHOME_DMX_HAS_RDM
enum class RdmChannelType : uint8_t {
  RDM_CHANNEL_TYPE_FIXED,
  RDM_CHANNEL_TYPE_DYNAMIC,
};

struct RdmChannel {
  RdmChannelType type{RdmChannelType::RDM_CHANNEL_TYPE_FIXED};
  bool word{false};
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
#ifdef USE_DMX_RDM_CONTROLLER
  void set_static_controller(DMXStaticController *controller){this->static_controller_=controller;}
#endif
#ifdef USE_DMX_RDM_NETWORK
  void set_rdm_network(bool ethernet,uint32_t id,uint16_t type,const std::string &label,uint32_t period){
    this->network_service_.configure(ethernet,id,type,label,period);
  }
#endif
#ifdef ESP_DMX_V52_NETWORK_SET
  // Only from application setup before this hub starts. Actual owner also
  // supplies read-only snapshot and registers the whole profile in one call.
  using NetworkExecutionGate=bool (*)(void *);
#ifdef USE_ESP32
  // After UART selection and local commissioning/reconciliation, before setup.
  // Never publish a partial binding or provision NVS on network traffic.
  bool bind_network_product(DMXNetworkProduct &product, const v52_apply_ops_t &owner,
                            v52_network_ops_t snapshot, uint32_t delay_ms,
                            NetworkExecutionGate gate, void *ctx) {
    if (this->is_ready() || this->network_mutation_ || !gate || !gate(ctx))
      return false;
    const auto port = static_cast<dmx_port_t>(this->uart_num_);
    if (!product.prepare(port, owner, snapshot, delay_ms))
      return false;
    return this->set_rdm_network_owner(snapshot, product.mutation(), gate, ctx);
  }
#endif
  bool set_rdm_network_owner(v52_network_ops_t ops,DMXNetworkMutation *mutation,
                             NetworkExecutionGate gate,void *ctx){
    if(this->is_ready()||!mutation||!gate||!ops.set_mask||this->network_mutation_||
       !mutation->production_binding(ops))return false;
    this->network_ops_=ops;this->network_mutation_=mutation;this->network_gate_=gate;this->network_gate_ctx_=ctx;return true;
  }
#endif
  void loop() override;
  void dump_config() override;
  void set_autonomous_tx(bool enabled) { this->autonomous_tx_ = enabled; }
#ifdef ESP_DMX_V51_OWNER
  // Explicit C++ owner binding after setup. Gate must be nonblocking and close
  // during OTA/shutdown or unmeasured conditions. No owner in legacy TX/RX.
  using ControllerWindow = bool (*)(void *, uint64_t *slack_us, uint64_t *discovery_cost_us);
  bool attach_controller_owner(DMXControllerOwner *, ControllerWindow, void *);
  bool detach_controller_owner();
#endif
#if defined(DMX_HAS_AUTO_TX) || defined(USE_DMX_RDM_NETWORK) || defined(ESP_DMX_V52_NETWORK_SET) || \
    (defined(USE_DMX_RDM_CONTROLLER) && defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)) || \
    (defined(ESPHOME_DMX_HAS_RDM) && defined(ESP_DMX_V51_CONTROLS))
  void on_shutdown() override;
#endif
#ifdef DMX_HAS_AUTO_TX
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
#if defined(ESPHOME_DMX_HAS_RDM) && defined(ESP_DMX_V51_CONTROLS)
  enum class IdentifyResult : uint8_t { SUCCESS, REJECTED, UNCERTAIN, DEFERRED };
  struct IdentifyAction {
    uint16_t sub_device;
    void *context;
    // Called in the application loop, without the driver or responder mutex.
    // Confirm execution only when the action has finished; starting an
    // asynchronous automation is not SUCCESS.
    IdentifyResult (*execute)(void *, const v51_identify_op_t &);
    void (*stop)(void *){nullptr};
  };
  // Configure before setup; borrowed storage must outlive the installed port.
  bool set_rdm_identify(v51_identify_binding_t *binding, const IdentifyAction *actions,
                        size_t count, bool enable_timeout);
  // Application context only, after the action returned DEFERRED. Copy the
  // work identity before returning; the work reference itself is transient.
  bool confirm_rdm_identify_action(v51_identify_op_id_t identity, v51_identify_result_t result);
  bool confirm_rdm_identify_rollback(v51_identify_op_id_t identity);
#endif
#if defined(ESPHOME_DMX_HAS_RDM) && defined(ESP_DMX_V51_DIAGNOSTICS)
  void set_rdm_unit_number(uint32_t initial) {
    this->rdm_unit_initial_ = initial;
    this->rdm_unit_requested_ = true;
  }
  void set_rdm_comms(bool enabled) { this->rdm_comms_requested_ = enabled; }
#endif
#if defined(ESPHOME_DMX_HAS_RDM) && defined(ESP_DMX_V51_STATUS)
  void set_rdm_status(bool enabled) { this->rdm_status_requested_ = enabled; }
#endif
#if defined(ESPHOME_DMX_HAS_RDM) && defined(ESP_DMX_V51_PML)
  void set_rdm_pml(uint16_t manufacturer, uint16_t version) {
    this->rdm_pml_requested_ = true;
    this->rdm_pml_manufacturer_ = manufacturer;
    this->rdm_pml_version_ = version;
  }
#endif

  // Received and transmitted universes are deliberately kept separate.
  uint8_t get_rx_channel(uint16_t channel) const;
  uint8_t get_tx_channel(uint16_t channel) const;

  void set_slot(uint16_t channel, uint8_t value);

  // Sets a slot from a float level (0.0..1.0); out-of-range values are clamped, NaN is treated as 0.
  void set_slot_level(uint16_t channel, float level);

  void set_slots(uint16_t first_channel, const uint8_t *values, size_t count);
#ifdef USE_DMX_WORD_TX
  void set_word(uint16_t channel, float value);
  void set_word_level(uint16_t channel, float level);
#endif

  void set_rx_timeout(uint32_t timeout) { this->timeout_ms_ = timeout; }

#ifdef USE_SENSOR
#if DMX_WORD_SENSOR_COUNT > 0
  SLOT_LIST_REQUIRES(DMX_WORD_SENSOR_COUNT)
  void register_word_sensor(uint16_t channel, sensor::Sensor *sens) {
    this->word_sensors_.push_back({channel, sens, {}});
#ifdef ESPHOME_DMX_HAS_RDM
    RdmChannel binding{};
    binding.word = true;
    binding.dmx_address = channel;
    binding.sensor_entity = sens;
    this->rdm_channels_.push_back(binding);
#endif
  }
#endif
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
    binding.word = channel_number->word();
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
#ifdef ESP_DMX_V51_CONTROLS
  bool setup_rdm_identify_();
  void service_rdm_identify_();
  void quiesce_rdm_identify_();
  static bool rdm_identify_clock_(void *, uint64_t *);
#endif
#ifdef ESP_DMX_V51_STATUS
  bool setup_rdm_status_();
  void update_rdm_status_(bool new_frame, uint32_t now);
  static bool snapshot_rdm_status_(void *, rdm_sub_device_t, const v51_status_record_t **, size_t *);
#endif
#ifdef ESP_DMX_V51_PML
  static bool lookup_rdm_pml_(void *context, rdm_sub_device_t sub_device, rdm_pid_t pid,
                              v51_pml_channel_t *out, uint64_t *generation);
  bool setup_rdm_pml_();
#endif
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
#ifdef USE_DMX_RDM_CONTROLLER
  DMXStaticController *static_controller_{nullptr};
  bool static_controller_attempted_{false},static_controller_active_{false};
#endif
#ifdef USE_DMX_RDM_NETWORK
  DMXNetworkService network_service_;
#endif
#ifdef ESP_DMX_V52_NETWORK_SET
  v52_network_ops_t network_ops_{};
  DMXNetworkMutation *network_mutation_{nullptr};
  NetworkExecutionGate network_gate_{nullptr};
  void *network_gate_ctx_{nullptr};
#endif
#ifdef ESP_DMX_V51_OWNER
  DMXControllerOwner *controller_owner_{nullptr};
  ControllerWindow controller_window_{nullptr};
  void *controller_context_{nullptr};
#endif

  DMXMode mode_{DMXMode::DMX_MODE_RX};
  uint32_t tx_interval_ms_{25};

#ifdef USE_SENSOR
  [[no_unique_address]] SlotList<StaticChannelSensor, DMX_STATIC_SENSOR_COUNT> static_sensors_;
#if DMX_WORD_SENSOR_COUNT > 0
  SlotList<WordChannelSensor, DMX_WORD_SENSOR_COUNT> word_sensors_;
#endif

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
  [[no_unique_address]] SlotList<RdmChannel, DMX_STATIC_SENSOR_COUNT + DMX_DYNAMIC_SENSOR_COUNT + DMX_WORD_SENSOR_COUNT>
      rdm_channels_{};

  [[no_unique_address]] SlotList<std::array<char, 33>, DMX_STATIC_SENSOR_COUNT + DMX_DYNAMIC_SENSOR_COUNT + DMX_WORD_SENSOR_COUNT>
      rdm_descriptions_{};

  [[no_unique_address]] SlotList<rdm_parameter_definition_t, DMX_STATIC_SENSOR_COUNT + DMX_DYNAMIC_SENSOR_COUNT + DMX_WORD_SENSOR_COUNT>
      rdm_definitions_{};

  const rdm_parameter_definition_t *rdm_supported_parameters_definition_{nullptr};
  bool rdm_registration_complete_{false};
#ifdef ESP_DMX_V51_DIAGNOSTICS
  uint32_t rdm_unit_initial_{0};
  bool rdm_unit_requested_{false};
  bool rdm_comms_requested_{false};
#endif
#ifdef ESP_DMX_V51_STATUS
  bool rdm_status_requested_{false};
  bool rdm_status_seen_{false};
  bool rdm_status_observed_{false};
  bool rdm_status_reported_{false};
  bool rdm_status_attempted_{false};
  uint32_t rdm_status_attempt_ms_{0};
  // 0=settled healthy, 1=settled loss, 2=pending reconciliation.
  // Read only by the RDM task; no mutable record crosses task ownership.
  std::atomic<uint8_t> rdm_status_view_{0};
#endif
#ifdef ESP_DMX_V51_PML
  bool rdm_pml_requested_{false};
  uint16_t rdm_pml_manufacturer_{0};
  uint16_t rdm_pml_version_{0};
#endif
  SemaphoreHandle_t rdm_mutex_{nullptr};
  TaskHandle_t rdm_task_handle_{nullptr};

  std::atomic_bool rdm_update_pending_{false};
#ifdef ESP_DMX_V51_CONTROLS
  v51_identify_binding_t *rdm_identify_{nullptr};
  const IdentifyAction *rdm_identify_actions_{nullptr};
  v51_identify_bank_owner_t rdm_identify_timeout_owner_{};
  v51_identify_op_id_t rdm_identify_pending_{};
  v51_identify_result_t rdm_identify_result_{};
  uint64_t rdm_identify_confirmed_at_{0};
  bool rdm_identify_timeout_{false};
  bool rdm_identify_stopped_{false};
  bool rdm_identify_awaiting_{false};
  bool rdm_identify_executing_{false};
#endif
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
