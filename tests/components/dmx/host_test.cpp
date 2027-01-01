#ifdef USE_HOST
#include <gtest/gtest.h>
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include "esphome/components/sensor/filter.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/number/number.h"
#include "esphome/core/automation.h"
#include <esp_dmx.h>
#include <limits>
#include <type_traits>

namespace esphome {
struct DMXTestApplication {
  static void wake_loop_isrsafe(int *) { App.wake_loop_threadsafe(); }
};
}  // namespace esphome

static constexpr BaseType_t DMX_TEST_RTOS_SUCCESS = 1;
static constexpr TickType_t DMX_TEST_MAX_DELAY = std::numeric_limits<TickType_t>::max();
static constexpr unsigned DMX_TEST_IDLE_PRIORITY = 0;
#define pdTRUE DMX_TEST_RTOS_SUCCESS
#define pdPASS DMX_TEST_RTOS_SUCCESS
#define portMAX_DELAY DMX_TEST_MAX_DELAY
#define tskIDLE_PRIORITY DMX_TEST_IDLE_PRIORITY
#ifdef DMX_HOST_COMMIT_TEST
extern "C" {
void native_commit_start();
void native_commit_write(uint8_t value);
unsigned native_commit_attempts();
unsigned native_commit_last();
unsigned native_commit_value();
unsigned native_commit_staged();
void native_commit_recover();
void native_commit_end();
}
#endif
#define USE_ESP32
#define Application DMXTestApplication
#undef DMX_STATIC_SENSOR_COUNT
#undef DMX_DYNAMIC_SENSOR_COUNT
static constexpr size_t TEST_STATIC_SENSOR_COUNT = 2;
static constexpr size_t TEST_DYNAMIC_SENSOR_COUNT = 1;
#define DMX_STATIC_SENSOR_COUNT TEST_STATIC_SENSOR_COUNT
#define DMX_DYNAMIC_SENSOR_COUNT TEST_DYNAMIC_SENSOR_COUNT
// NOLINTNEXTLINE(bugprone-suspicious-include): exercise the production component against driver doubles.
#include "esphome/components/dmx/dmx.cpp"
#include "esphome/components/dmx/dmx_identify.h"
#ifdef DMX_HOST_IDENTIFY_TEST
#include "esphome/core/base_automation.h"
#endif
#undef tskIDLE_PRIORITY
#undef portMAX_DELAY
#undef pdPASS
#undef pdTRUE
#undef Application
#undef USE_ESP32
#undef DMX_STATIC_SENSOR_COUNT
#undef DMX_DYNAMIC_SENSOR_COUNT

namespace esphome::dmx::testing {

#ifdef DMX_HOST_IDENTIFY_TEST
extern "C" {
v51_identify_binding_t *native_identify_begin();
bool native_identify_set(bool active);
bool native_identify_timeout();
bool native_identify_get();
bool native_identify_unlocked();
void native_identify_end();
}
#endif

class RelayAction : public Action<float> {
 public:
  bool state{false};
  unsigned calls{0};

  void play(const float &value) override {
    this->state = value >= 128;
    this->calls++;
  }
};

static float timeout_value() { return -9.0f; }

class TestTimeoutFilter : public sensor::TimeoutFilterConfigured {
 public:
  explicit TestTimeoutFilter(uint32_t period) : TimeoutFilterConfigured(period, timeout_value) {}
  uint32_t started_at() const { return this->timeout_start_time_; }
};

static_assert(std::is_same_v<decltype(dmx_packet_t::size), size_t>);
static_assert(std::is_same_v<decltype(&dmx_driver_install),
                             bool (*)(dmx_port_t, const dmx_config_t *, const dmx_personality_t *, int)>);
static_assert(std::is_same_v<decltype(&dmx_write), size_t (*)(dmx_port_t, const void *, size_t)>);
static_assert(std::is_same_v<decltype(&dmx_read), size_t (*)(dmx_port_t, void *, size_t)>);
static_assert(std::is_same_v<decltype(&dmx_receive_dmx), size_t (*)(dmx_port_t, dmx_packet_t *, size_t, TickType_t)>);
static_assert(std::is_same_v<decltype(&dmx_receive_dmx_into),
                             dmx_receive_result_t (*)(dmx_port_t, void *, size_t, int, dmx_packet_t *, TickType_t)>);
static_assert(std::is_same_v<decltype(&dmx_parameter_try_snapshot),
                             bool (*)(dmx_port_t, const dmx_parameter_snapshot_item_t *, size_t, uint64_t *)>);
static_assert(std::is_same_v<decltype(&dmx_driver_delete), bool (*)(dmx_port_t)>);
static_assert(std::is_same_v<decltype(&dmx_set_pin), bool (*)(dmx_port_t, int, int, int)>);
static_assert(std::is_same_v<decltype(&dmx_wait_sent), bool (*)(dmx_port_t, TickType_t)>);
static_assert(std::is_same_v<decltype(&dmx_send_num), size_t (*)(dmx_port_t, size_t)>);
static_assert(
    std::is_same_v<decltype(&dmx_set_rx_ready_callback), bool (*)(dmx_port_t, dmx_rx_ready_callback_t, void *)>);

class DMXHost : public ::testing::Test {
 protected:
  void SetUp() override {
#ifdef USE_OTA_STATE_LISTENER
    *ota::get_global_ota_callback() = ota::OTAGlobalCallback{};
#endif
    this->previous_component_ = App.get_current_component();
    this->previous_source_ = App.get_current_source();
    this->previous_tick_ = App.get_loop_component_start_time();
    this->previous_wake_ = g_wake_requested.load();
    ASSERT_EQ(internal::g_wake_socket_fd, -1) << "DMX host tests require an uninitialized wake socket";
    dmx_test::parameters.clear();
    dmx_test::reads = 0;
    dmx_test::fail_copy = false;
    dmx_test::fail_receive = false;
    dmx_test::running = false;
    dmx_test::fail_start = false;
    dmx_test::fail_update = false;
    dmx_test::fail_stop = false;
    dmx_test::auto_fault = false;
    dmx_test::tx_failed = false;
    dmx_test::master.clear();
    dmx_test::parameter_writes = 0;
    dmx_test::fail_parameter_write = false;
    dmx_test::request_address = 0;
    dmx_test::frames.clear();
    dmx_test::snapshot.clear();
    dmx_test::sent = 0;
    dmx_test::channel_one = 0;
    dmx_test::busy = false;
    dmx_test::wait_ticks = std::numeric_limits<TickType_t>::max();
    dmx_test::written_size = 0;
    dmx_test::sent_size = 0;
    dmx_test::rx_callback = nullptr;
    dmx_test::rx_context = nullptr;
    dmx_test::callback_port = 0;
  }

  void TearDown() override {
#ifdef USE_OTA_STATE_LISTENER
    *ota::get_global_ota_callback() = ota::OTAGlobalCallback{};
#endif
    dmx_set_rx_ready_callback(dmx_test::callback_port, nullptr, nullptr);
    EXPECT_FALSE(test_rdm_mutex);
    dmx_test::parameters.clear();
    dmx_test::frames.clear();
    dmx_test::snapshot.clear();
    LoopBlockingGuard restore{this->previous_component_, this->previous_source_, this->previous_tick_};
    g_wake_requested.store(this->previous_wake_);
  }

  void tick(DMXComponent &component, uint32_t now) {
    LoopBlockingGuard clock{nullptr, nullptr, now};
    component.loop();
  }

  void filter_tick(TestTimeoutFilter &filter, uint32_t now) {
    LoopBlockingGuard clock{nullptr, nullptr, now};
    filter.loop();
  }

  void wait_elapsed(uint32_t started, uint32_t duration) {
    while (millis() - started < duration)
      delay(1);
  }

  void frame(std::initializer_list<uint8_t> slots) {
    std::vector<uint8_t> data{0};
    data.insert(data.end(), slots.begin(), slots.end());
    dmx_test::frames.push_back(data);
  }

  Component *previous_component_{nullptr};
  const LogString *previous_source_{nullptr};
  uint32_t previous_tick_{0};
  uint8_t previous_wake_{0};
};

TEST_F(DMXHost, IdenticalFramesRefreshFilterAndRunCallbacks) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  sensor::Sensor sensor;
  TestTimeoutFilter filter(80);
  sensor.add_filter(&filter);
  component.register_channel_sensor(1, &sensor);
  unsigned raw_count = 0;
  unsigned value_count = 0;
  Trigger<float> trigger;
  Automation<float> automation(&trigger);
  RelayAction relay;
  automation.add_action(&relay);
  sensor.add_on_raw_state_callback([&](float) { raw_count++; });
  sensor.add_on_state_callback([&](float value) {
    value_count++;
    trigger.trigger(value);
  });
  this->frame({255});
  this->tick(component, millis());
  EXPECT_TRUE(relay.state);
  relay.state = false;
  const uint32_t first_start = filter.started_at();
  this->wait_elapsed(first_start, 60);
  this->frame({255});
  this->tick(component, millis());
  const uint32_t second_start = filter.started_at();
  ASSERT_GT(second_start - first_start, 0);
  EXPECT_TRUE(relay.state);
  this->wait_elapsed(first_start, 81);
  ASSERT_LT(millis() - second_start, 80);
  this->filter_tick(filter, millis());
  EXPECT_FLOAT_EQ(sensor.state, 255);
  EXPECT_EQ(raw_count, 2);
  EXPECT_EQ(value_count, 2);
  this->wait_elapsed(second_start, 80);
  this->filter_tick(filter, millis());
  EXPECT_FLOAT_EQ(sensor.state, -9);
  this->frame({255});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(sensor.state, 255);
  EXPECT_EQ(raw_count, 3);
  this->frame({0});
  this->tick(component, millis());
  EXPECT_FALSE(relay.state);
  relay.state = true;
  this->frame({0});
  this->tick(component, millis());
  EXPECT_FALSE(relay.state);
  EXPECT_EQ(raw_count, 5);
  EXPECT_EQ(relay.calls, 6);
}

TEST_F(DMXHost, DMXTimeoutAndSameValueRecovery) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  sensor::Sensor sensor;
  component.register_channel_sensor(1, &sensor);
  component.set_rx_timeout(20);
  this->frame({77});
  this->tick(component, millis());
  this->frame({77});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(sensor.state, 77);
  const uint32_t last_frame = millis();
  this->wait_elapsed(last_frame, 21);
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(sensor.state, -1);
  this->frame({77});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(sensor.state, 77);
}

TEST_F(DMXHost, ShortFrameKeepsTrailingValueWithoutRefreshingItsFilter) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  sensor::Sensor first;
  sensor::Sensor second;
  TestTimeoutFilter filter(40);
  second.add_filter(&filter);
  component.register_channel_sensor(1, &first);
  component.register_channel_sensor(2, &second);
  this->frame({10, 20});
  this->tick(component, millis());
  const uint32_t last_present = filter.started_at();
  this->wait_elapsed(last_present, 5);
  this->frame({11});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(first.state, 11);
  EXPECT_FLOAT_EQ(second.state, 20);
  EXPECT_EQ(component.get_rx_channel(2), 20);
  EXPECT_EQ(filter.started_at(), last_present);
  this->wait_elapsed(last_present, 40);
  this->filter_tick(filter, millis());
  EXPECT_FLOAT_EQ(second.state, -9);
}

#ifdef DMX_HOST_COMMIT_TEST
TEST_F(DMXHost, NativeCommitUsesComponentInterval) {
  native_commit_start();
  DMXComponent component;
  component.set_uart_num(0);
  component.set_rdm_enabled(true);
  component.set_rdm_unit_number(0);
  component.call();
  EXPECT_TRUE(component.is_ready());
  if (component.is_ready()) {
    native_commit_write(7);
    const auto wait_for_attempt = [](unsigned target) {
      const auto start = millis();
      while (native_commit_attempts() < target && millis() - start < 8000) {
        App.scheduler.call(millis());
        delay(10);
      }
    };
    wait_for_attempt(1);
    EXPECT_EQ(native_commit_attempts(), 1u);
    EXPECT_EQ(native_commit_last(), 7u);
    EXPECT_EQ(native_commit_staged(), 1u);
    native_commit_write(18);
    EXPECT_EQ(native_commit_value(), 18u);
    native_commit_recover();
    wait_for_attempt(2);
    EXPECT_EQ(native_commit_attempts(), 2u);
    EXPECT_EQ(native_commit_last(), 18u);
    EXPECT_EQ(native_commit_staged(), 0u);
    const auto start = millis();
    while (millis() - start < 5500) {
      App.scheduler.call(millis());
      delay(10);
    }
    EXPECT_EQ(native_commit_attempts(), 2u);
  }
  component.on_shutdown();
  native_commit_end();
}
#endif

#ifdef DMX_HOST_IDENTIFY_TEST
TEST_F(DMXHost, RegisteredIdentifyConfirmsThroughAutomationAction) {
  class IdentifyComponent : public DMXComponent {
   public:
    void dispatch_ready() {
      this->rdm_update_pending_.store(true);
      this->loop();
    }
  } component;
  native_identify_begin();
  struct NativeCleanup {
    ~NativeCleanup() { native_identify_end(); }
  } cleanup;
  component.set_uart_num(0);
  component.set_rdm_enabled(true);
  DMXIdentifyTrigger trigger(&component, false);
  Automation<bool, DMXIdentifyRequest> automation(&trigger);
  DMXIdentifyConfirmAction<bool, DMXIdentifyRequest> confirm(&component);
  confirm.set_request([](bool, DMXIdentifyRequest request) { return request; });
  confirm.set_result(V51_IDENTIFY_RESULT_SUCCESS);
  automation.add_actions({&confirm});
  DMXIdentifyAutomationOwner<1> owner;
  owner.set_target(0, 0, &trigger);
  owner.install(&component, 100, false);
  component.call();
  ASSERT_TRUE(component.is_ready());
  ASSERT_TRUE(native_identify_set(true));
  EXPECT_FALSE(native_identify_get());
  component.dispatch_ready();
  EXPECT_TRUE(native_identify_get());

  // An in-flight automation delay must not run its next action on shutdown.
  Automation<bool, DMXIdentifyRequest> delayed(&trigger);
  DelayAction<bool, DMXIdentifyRequest> wait;
  wait.set_delay([](bool, DMXIdentifyRequest) -> uint32_t { return 1; });
  unsigned late_calls = 0;
  LambdaAction<bool, DMXIdentifyRequest> late(
      [&late_calls](bool, DMXIdentifyRequest) { ++late_calls; });
  delayed.add_actions({&wait, &late});
  ASSERT_TRUE(native_identify_set(false));
  component.dispatch_ready();
  ASSERT_TRUE(trigger.is_action_running());
  component.on_shutdown();
  EXPECT_FALSE(trigger.is_action_running());
  delay(2);
  App.scheduler.call(millis());
  EXPECT_EQ(late_calls, 0u);
}

TEST_F(DMXHost, RegisteredIdentifyRunsActionAndSchedulerInApplicationContext) {
  class IdentifyComponent : public DMXComponent {
   public:
    void dispatch_ready() {
      this->rdm_update_pending_.store(true);
      this->loop();
    }
  };
  struct Output {
    RelayAction action;
    v51_identify_op_id_t deferred{};
    bool reject{false};
  } output;
  auto *binding = native_identify_begin();
  struct NativeCleanup {
    ~NativeCleanup() { native_identify_end(); }
  } cleanup;
  const DMXComponent::IdentifyAction action{
      0, &output, [](void *ctx, const v51_identify_op_t &work) {
        EXPECT_TRUE(native_identify_unlocked());
        EXPECT_FALSE(test_rdm_mutex);
        auto &out = *static_cast<Output *>(ctx);
        if (out.reject)
          return DMXComponent::IdentifyResult::REJECTED;
        if (work.active) {
          out.deferred = work.identity;
          return DMXComponent::IdentifyResult::DEFERRED;
        }
        out.action.play(0.0f);
        return DMXComponent::IdentifyResult::SUCCESS;
      }};
  IdentifyComponent component;
  component.set_uart_num(0);
  component.set_rdm_enabled(true);
  ASSERT_TRUE(component.set_rdm_identify(binding, &action, 1, true));
  component.call();
  ASSERT_TRUE(component.is_ready());
  ASSERT_TRUE(native_identify_timeout());
  output.reject = true;
  ASSERT_TRUE(native_identify_set(true));
  component.dispatch_ready();
  EXPECT_FALSE(native_identify_get());
  EXPECT_EQ(output.action.calls, 0u);
  output.reject = false;
  ASSERT_TRUE(native_identify_set(true));
  EXPECT_EQ(output.action.calls, 0u);
  component.dispatch_ready();
  EXPECT_FALSE(native_identify_get());
  ASSERT_NE(output.deferred.id, 0u);
  auto stale = output.deferred;
  ++stale.generation;
  EXPECT_FALSE(component.confirm_rdm_identify_action(stale, V51_IDENTIFY_RESULT_SUCCESS));
  output.action.play(255.0f);
  ASSERT_TRUE(component.confirm_rdm_identify_action(output.deferred, V51_IDENTIFY_RESULT_SUCCESS));
  EXPECT_FALSE(component.confirm_rdm_identify_action(output.deferred, V51_IDENTIFY_RESULT_SUCCESS));
  App.scheduler.call(millis());
  EXPECT_TRUE(native_identify_get());
  EXPECT_TRUE(output.action.state);
  EXPECT_EQ(output.action.calls, 1u);
  const auto started = millis();
  while (output.action.calls < 2 && millis() - started < 2500) {
    App.scheduler.call(millis());
    delay(5);
  }
  EXPECT_EQ(output.action.calls, 2u);
  EXPECT_FALSE(native_identify_get());
  EXPECT_FALSE(output.action.state);
  component.on_shutdown();
  EXPECT_FALSE(native_identify_set(true));
  App.scheduler.call(millis());
  EXPECT_EQ(output.action.calls, 2u);
}
#endif

TEST_F(DMXHost, SelectionChangeUsesCachedChannelWithoutFrame) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  sensor::Sensor selected;
  DMXChannelNumber number(&component, 1, false);
  number.traits.set_min_value(1);
  number.traits.set_max_value(512);
  number.traits.set_step(1);
  component.register_dynamic_channel_sensor(&number, &selected);
  component.setup();
  this->frame({10, 20});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(selected.state, 10);
  number.make_call().set_value(2).perform();
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(selected.state, 20);
}

TEST_F(DMXHost, DynamicChannelRestoresOnlyWhenEnabled) {
  struct PreferenceScope {
    host::HostPreferences preferences;
    ESPPreferences *previous_global{global_preferences};
    host::HostPreferences *previous_host{host::host_preferences};

    PreferenceScope() {
      global_preferences = &this->preferences;
      host::host_preferences = &this->preferences;
    }
    ~PreferenceScope() {
      global_preferences = this->previous_global;
      host::host_preferences = this->previous_host;
    }
  } preferences;

  DMXComponent first;
  first.set_rdm_enabled(false);
  DMXChannelNumber first_number(&first, 17, true);
  first_number.traits.set_min_value(1);
  first_number.traits.set_max_value(512);
  first_number.traits.set_step(1);
  sensor::Sensor first_sensor;
  first.register_dynamic_channel_sensor(&first_number, &first_sensor);
  first.setup();
  EXPECT_EQ(first_number.state, 17);
  first_number.make_call().set_value(512).perform();
  EXPECT_EQ(first_number.state, 512);

  for (const bool restore : {false, true}) {
    DMXComponent restarted;
    restarted.set_rdm_enabled(false);
    DMXChannelNumber restored_number(&restarted, 17, restore);
    sensor::Sensor restored_sensor;
    restarted.register_dynamic_channel_sensor(&restored_number, &restored_sensor);
    restarted.setup();
    EXPECT_EQ(restored_number.state, restore ? 512 : 17);
  }
}

TEST_F(DMXHost, RegisteredCallbackWakesHostAndCanBeRemoved) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  component.set_uart_num(1);
  component.setup();
  ASSERT_NE(dmx_test::rx_callback, nullptr);
  EXPECT_EQ(dmx_test::callback_port, 1);
  EXPECT_EQ(dmx_test::rx_context, nullptr);
  g_wake_requested.store(0);
  BaseType_t task_awoken = 0;
  dmx_test::rx_callback(dmx_test::callback_port, dmx_test::rx_context, &task_awoken);
  EXPECT_TRUE(g_wake_requested.load());
  ASSERT_TRUE(dmx_set_rx_ready_callback(1, nullptr, nullptr));
  EXPECT_EQ(dmx_test::rx_callback, nullptr);
}

TEST_F(DMXHost, QueuedFramesCoalesceAndKeepLongFrameTail) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  sensor::Sensor first;
  sensor::Sensor second;
  unsigned first_calls = 0;
  unsigned second_calls = 0;
  first.add_on_state_callback([&](float) { first_calls++; });
  second.add_on_state_callback([&](float) { second_calls++; });
  component.register_channel_sensor(1, &first);
  component.register_channel_sensor(2, &second);
  this->frame({10, 20});
  this->frame({11});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(first.state, 11);
  EXPECT_FLOAT_EQ(second.state, 20);
  EXPECT_EQ(first_calls, 1);
  EXPECT_EQ(second_calls, 1);
}

class RdmTestComponent : public DMXComponent {
 public:
  bool sync_pending() const { return this->rdm_update_pending_.load(); }
  void request_sync() { this->rdm_update_pending_.store(true); }
  size_t controller_set(uint16_t address) {
    const rdm_header_t header{1, 0x8001, sizeof(address)};
    const auto *definition = rdm_definition_get(1, header.sub_device, header.pid);
    if (definition->set.handler == nullptr)
      return 0;
    dmx_test::request_address = address;
    if (xSemaphoreTake(this->rdm_mutex_, 0) != DMX_TEST_RTOS_SUCCESS)
      return 0;
    const auto result = definition->set.handler(1, definition, &header, nullptr);
    this->rdm_update_pending_.store(true);
    xSemaphoreGive(this->rdm_mutex_);
    return result;
  }

  uint16_t controller_address() const { return dmx_test::parameters.at({1, 0x8001}).value; }
};

TEST_F(DMXHost, RdmAndNumberSelectRealSlotsWithoutAnotherFrame) {
  RdmTestComponent component;
  DMXChannelNumber number(&component, 1, false);
  sensor::Sensor sensor;
  number.traits.set_min_value(1);
  number.traits.set_max_value(512);
  number.traits.set_step(1);
  component.register_dynamic_channel_sensor(&number, &sensor);
  component.setup();

  this->frame({10, 20, 30});
  this->tick(component, 100);
  EXPECT_EQ(sensor.state, 10);
  number.make_call().set_value(2).perform();
  this->tick(component, 101);
  EXPECT_EQ(component.controller_address(), 2);
  EXPECT_EQ(sensor.state, 20);

  ASSERT_NE(component.controller_set(3), 0);
  this->tick(component, 102);
  EXPECT_EQ(number.state, 3);
  EXPECT_EQ(sensor.state, 30);
  EXPECT_EQ(component.controller_set(513), 0);
  EXPECT_EQ(component.controller_address(), 3);
  const auto writes = dmx_test::parameter_writes;
  this->tick(component, 103);
  EXPECT_EQ(dmx_test::parameter_writes, writes);
}

TEST_F(DMXHost, LatestSuccessfulChannelChangeWins) {
  RdmTestComponent component;
  DMXChannelNumber number(&component, 1, false);
  sensor::Sensor sensor;
  number.traits.set_min_value(1);
  number.traits.set_max_value(512);
  number.traits.set_step(1);
  std::vector<float> published;
  number.add_on_state_callback([&](float state) {
    EXPECT_FALSE(test_rdm_mutex);
    published.push_back(state);
  });
  component.register_dynamic_channel_sensor(&number, &sensor);
  component.setup();

  this->frame({10, 20, 30, 40});
  this->tick(component, 100);
  ASSERT_NE(component.controller_set(2), 0);
  ASSERT_NE(component.controller_set(3), 0);
  number.make_call().set_value(4).perform();
  EXPECT_EQ(number.state, 4);
  this->tick(component, 101);
  EXPECT_EQ(sensor.state, 40);
  EXPECT_EQ(component.controller_address(), 4);

  ASSERT_NE(component.controller_set(2), 0);
  ASSERT_NE(component.controller_set(3), 0);
  this->tick(component, 102);
  EXPECT_EQ(sensor.state, 30);
  EXPECT_EQ(number.state, 3);

  dmx_test::fail_parameter_write = true;
  number.make_call().set_value(2).perform();
  EXPECT_EQ(number.state, 3);
  EXPECT_EQ(component.controller_address(), 3);
  dmx_test::fail_parameter_write = false;
  number.make_call().set_value(2).perform();
  this->tick(component, 103);
  EXPECT_EQ(sensor.state, 20);
  EXPECT_EQ(component.controller_address(), 2);
  EXPECT_EQ(published, (std::vector<float>{1, 4, 3, 2}));
}

TEST_F(DMXHost, StaticRdmChannelIsGetOnly) {
  RdmTestComponent component;
  sensor::Sensor sensor;
  component.register_channel_sensor(17, &sensor);
  component.setup();
  const auto *definition = rdm_definition_get(1, 1, 0x8001);
  ASSERT_NE(definition->get.handler, nullptr);
  EXPECT_EQ(definition->set.handler, nullptr);
  EXPECT_EQ(component.controller_set(2), 0);
  EXPECT_EQ(component.controller_address(), 17);
}

TEST_F(DMXHost, TransmitRespectsIntervalAndRetriesBusyWithoutLosingChanges) {
  DMXComponent component;
  component.set_rdm_enabled(false);
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_tx_interval(25);
  component.set_slot(1, 42);
  this->tick(component, 24);
  EXPECT_EQ(dmx_test::sent, 0);
  dmx_test::busy = true;
  this->tick(component, 25);
#ifdef DMX_HAS_TX_IS_IDLE
  EXPECT_EQ(dmx_test::wait_ticks, UINT32_MAX);
#else
  EXPECT_EQ(dmx_test::wait_ticks, 0);
#endif
  EXPECT_EQ(dmx_test::sent, 0);
  EXPECT_EQ(dmx_test::written_size, 0);
  component.set_slot(1, 99);
  dmx_test::busy = false;
  this->tick(component, 26);
  EXPECT_EQ(dmx_test::sent, 1);
  EXPECT_EQ(dmx_test::channel_one, 99);
  EXPECT_EQ(dmx_test::written_size, DMX_PACKET_SIZE);
  EXPECT_EQ(dmx_test::sent_size, DMX_PACKET_SIZE);
  this->tick(component, 50);
  EXPECT_EQ(dmx_test::sent, 1);
  this->tick(component, 51);
  EXPECT_EQ(dmx_test::sent, 2);
}
TEST_F(DMXHost, SnapshotRetriesMutationDuringPublicationAndSkipsUnchangedRequests) {
  RdmTestComponent component;
  DMXChannelNumber number(&component, 1, false);
  sensor::Sensor sensor;
  component.register_dynamic_channel_sensor(&number, &sensor);
  component.setup();
  this->tick(component, 100);
  const auto reads = dmx_test::reads;
  component.request_sync();
  this->tick(component, 101);
  EXPECT_EQ(dmx_test::reads, reads);
  number.add_on_state_callback([&](float state) {
    EXPECT_FALSE(test_rdm_mutex);
    if (state == 2) {
      const uint16_t address = 3;
      EXPECT_EQ(dmx_parameter_set(1, 1, 0x8001, &address, sizeof(address)), sizeof(address));
    }
  });
  ASSERT_NE(component.controller_set(2), 0);
  dmx_test::fail_copy = true;
  this->tick(component, 102);
  EXPECT_EQ(number.channel(), 1);
  dmx_test::fail_copy = false;
  this->tick(component, 103);
  EXPECT_EQ(number.channel(), 2);
  this->tick(component, 104);
  EXPECT_EQ(number.channel(), 3);
}

TEST_F(DMXHost, InvalidSnapshotAddressDoesNotScheduleRetry) {
  RdmTestComponent component;
  DMXChannelNumber number(&component, 1, false);
  sensor::Sensor sensor;
  component.register_dynamic_channel_sensor(&number, &sensor);
  component.setup();
  this->tick(component, 100);
  for (uint16_t address : {0, 513}) {
    ASSERT_EQ(dmx_parameter_set(1, 1, 0x8001, &address, sizeof(address)), sizeof(address));
    component.request_sync();
    this->tick(component, 101);
    EXPECT_EQ(number.channel(), 1);
    EXPECT_FALSE(component.sync_pending());
    const auto reads = dmx_test::reads;
    component.request_sync();
    this->tick(component, 102);
    EXPECT_EQ(dmx_test::reads, reads);
  }
  ASSERT_NE(component.controller_set(2), 0);
  this->tick(component, 103);
  EXPECT_EQ(number.channel(), 2);
}

TEST_F(DMXHost, DirectDrainBudgetAndPrefix512) {
  DMXComponent component;
  sensor::Sensor sensor;
  component.set_rdm_enabled(false);
  component.register_channel_sensor(512, &sensor);
  component.setup();
  unsigned calls = 0;
  sensor.add_on_raw_state_callback([&](float) { ++calls; });
  for (int i = 0; i < 4; ++i)
    dmx_test::frames.push_back({1, 3});
  std::vector<uint8_t> full(513, 42);
  full[0] = 0;
  dmx_test::frames.push_back(full);
  this->frame({9});
  this->tick(component, 100);
  EXPECT_EQ(calls, 0);
  EXPECT_EQ(dmx_test::frames.size(), 2);
  uint8_t bytes[513]{};
  auto lambda_read = [&]() { return dmx_read(1, bytes, sizeof(bytes)); };
  EXPECT_EQ(lambda_read(), 2);
  EXPECT_EQ(bytes[0], 1);
  EXPECT_EQ(component.get_rx_channel(1), 0);
  this->tick(component, 101);
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(sensor.state, 42);
  EXPECT_EQ(lambda_read(), 2);
  EXPECT_EQ(bytes[1], 9);
  EXPECT_EQ(component.get_rx_channel(512), 42);
  dmx_test::frames.push_back({1, 55});
  this->tick(component, 102);
  EXPECT_EQ(component.get_rx_channel(1), 9);
  EXPECT_EQ(lambda_read(), 2);
  EXPECT_EQ(bytes[1], 55);
  this->frame({});
  this->tick(component, 102);
  EXPECT_EQ(lambda_read(), 1);
  EXPECT_EQ(calls, 1);
  // Disabled before acquisition has the same contract as an empty poll.
  this->tick(component, 103);
  EXPECT_EQ(component.get_rx_channel(512), 42);
  dmx_test::fail_receive = true;
  this->tick(component, 104);
  this->tick(component, 105);
  EXPECT_EQ(component.get_rx_channel(512), 0);
  EXPECT_EQ(calls, 1);
  dmx_test::fail_receive = false;
  this->frame({7});
  this->tick(component, 106);
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(component.get_rx_channel(1), 7);
  EXPECT_EQ(component.get_rx_channel(512), 0);
}

TEST_F(DMXHost, AutonomousFirstFrameBatchAndShutdown) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_rdm_enabled(false);
  component.set_autonomous_tx(true);
  component.setup();
  component.set_slot(1, 77);
  this->tick(component, 24);
  EXPECT_FALSE(dmx_test::running);
  this->tick(component, 25);
  ASSERT_TRUE(dmx_test::running);
  ASSERT_EQ(dmx_test::master.size(), 513);
  EXPECT_EQ(dmx_test::master[1], 77);
  const uint8_t rgbw[] = {7, 8, 9, 10};
  component.set_slots(509, rgbw, sizeof(rgbw));
  EXPECT_EQ(dmx_test::master.back(), 10);
  this->tick(component, 1000);
  EXPECT_EQ(dmx_test::sent, 0);
  component.on_shutdown();
  this->tick(component, 1025);
  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);
}
TEST_F(DMXHost, AutonomousStartFailureAndRetry) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_rdm_enabled(false);
  component.set_autonomous_tx(true);
  component.setup();

  dmx_test::fail_start = true;
  component.set_slot(1, 41);
  this->tick(component, 25);
  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 1);
  EXPECT_EQ(dmx_test::channel_one, 41);

  dmx_test::fail_start = false;
  component.set_slot(1, 82);
  this->tick(component, 1000);
  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::channel_one, 82);

  this->tick(component, 1025);
  ASSERT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::master[1], 82);

  component.on_shutdown();
  EXPECT_FALSE(dmx_test::running);
}

TEST_F(DMXHost, AutonomousUpdateFailureAndStopRetry) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_rdm_enabled(false);
  component.set_autonomous_tx(true);
  component.setup();

  this->tick(component, 25);
  ASSERT_TRUE(dmx_test::running);

  dmx_test::fail_update = true;
  dmx_test::fail_stop = true;
  component.set_slot(1, 91);

  this->tick(component, 50);
  EXPECT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);

  component.set_slot(1, 92);
  this->tick(component, 75);
  EXPECT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);

  dmx_test::fail_stop = false;
  dmx_test::fail_update = false;
  dmx_test::tx_failed = true;

  this->tick(component, 100);
  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 1);
  EXPECT_EQ(dmx_test::channel_one, 92);

  component.set_slot(1, 93);
  this->tick(component, 1075);
  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::channel_one, 93);

  this->tick(component, 1100);
  ASSERT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::master[1], 93);

  component.on_shutdown();
  EXPECT_FALSE(dmx_test::running);
}

TEST_F(DMXHost, AutonomousDriverFaultRecovery) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_rdm_enabled(false);
  component.set_autonomous_tx(true);
  component.setup();

  this->tick(component, 25);
  ASSERT_TRUE(dmx_test::running);

  dmx_test::auto_fault = true;
  dmx_test::tx_failed = true;
  this->tick(component, 50);

  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 1);

  dmx_test::auto_fault = false;
  component.set_slot(1, 123);

  this->tick(component, 1050);
  ASSERT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::master[1], 123);

  component.on_shutdown();
  EXPECT_FALSE(dmx_test::running);
}

TEST_F(DMXHost, LegacyRecoversAfterTransmissionFailure) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_rdm_enabled(false);
  component.set_autonomous_tx(false);
  component.setup();

  component.set_slot(1, 64);
  dmx_test::tx_failed = true;
  dmx_test::busy = true;

  this->tick(component, 25);
  EXPECT_EQ(dmx_test::sent, 0);

  dmx_test::busy = false;
  this->tick(component, 50);
  EXPECT_EQ(dmx_test::sent, 1);
  EXPECT_EQ(dmx_test::channel_one, 64);
  EXPECT_FALSE(dmx_test::tx_failed);
}

#ifdef USE_OTA_STATE_LISTENER
TEST_F(DMXHost, AutonomousOTAPauseAndRecovery) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_autonomous_tx(true);
  component.setup();

  this->tick(component, 25);
  ASSERT_TRUE(dmx_test::running);

  auto &dispatcher = *ota::get_global_ota_callback();

  dmx_test::fail_stop = true;
  dispatcher.notify_ota_state(ota::OTA_STARTED, 0, 0, nullptr);
  EXPECT_TRUE(dmx_test::running);

  component.set_slot(1, 123);
  this->tick(component, 50);
  EXPECT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);

  dmx_test::fail_stop = false;
  this->tick(component, 75);
  EXPECT_FALSE(dmx_test::running);

  this->tick(component, 100);
  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);

  dispatcher.notify_ota_state(ota::OTA_ABORT, 0, 0, nullptr);
  this->tick(component, 125);
  ASSERT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::master[1], 123);

  dispatcher.notify_ota_state(ota::OTA_STARTED, 0, 0, nullptr);
  EXPECT_FALSE(dmx_test::running);

  component.set_slot(1, 234);
  dispatcher.notify_ota_state(ota::OTA_ERROR, 0, 1, nullptr);
  this->tick(component, 150);
  ASSERT_TRUE(dmx_test::running);
  EXPECT_EQ(dmx_test::master[1], 234);

  component.on_shutdown();
  EXPECT_FALSE(dmx_test::running);
}

TEST_F(DMXHost, AutonomousOTACompletedRemainsPaused) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_autonomous_tx(true);
  component.setup();

  this->tick(component, 25);
  ASSERT_TRUE(dmx_test::running);

  auto &dispatcher = *ota::get_global_ota_callback();

  dispatcher.notify_ota_state(ota::OTA_STARTED, 0, 0, nullptr);
  EXPECT_FALSE(dmx_test::running);

  dispatcher.notify_ota_state(ota::OTA_COMPLETED, 100, 0, nullptr);
  component.set_slot(1, 200);

  this->tick(component, 100);
  this->tick(component, 2000);

  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);

  component.on_shutdown();
}
#endif

TEST_F(DMXHost, AutonomousShutdownStopRetry) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_rdm_enabled(false);
  component.set_autonomous_tx(true);
  component.setup();

  this->tick(component, 25);
  ASSERT_TRUE(dmx_test::running);

  dmx_test::fail_stop = true;
  component.on_shutdown();

  EXPECT_TRUE(dmx_test::running);
  EXPECT_FALSE(component.teardown());

  this->tick(component, 100);
  EXPECT_EQ(dmx_test::sent, 0);

  dmx_test::fail_stop = false;
  EXPECT_TRUE(component.teardown());
  EXPECT_FALSE(dmx_test::running);
  EXPECT_TRUE(component.teardown());

  component.set_slot(1, 200);
  this->tick(component, 2000);

  EXPECT_FALSE(dmx_test::running);
  EXPECT_EQ(dmx_test::sent, 0);
}

}  // namespace esphome::dmx::testing
#endif
