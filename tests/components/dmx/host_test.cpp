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

#define USE_ESP32
#define Application DMXTestApplication
#undef DMX_STATIC_SENSOR_COUNT
#undef DMX_DYNAMIC_SENSOR_COUNT
#define DMX_STATIC_SENSOR_COUNT 2
#define DMX_DYNAMIC_SENSOR_COUNT 1
// NOLINTNEXTLINE(bugprone-suspicious-include): exercise the production component against driver doubles.
#include "esphome/components/dmx/dmx.cpp"
#undef Application
#undef USE_ESP32
#undef DMX_STATIC_SENSOR_COUNT
#undef DMX_DYNAMIC_SENSOR_COUNT

namespace esphome::dmx::testing {

class TestNumber : public number::Number {
 protected:
  void control(float value) override { this->publish_state(value); }
};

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
static_assert(std::is_same_v<decltype(&dmx_driver_delete), bool (*)(dmx_port_t)>);
static_assert(std::is_same_v<decltype(&dmx_set_pin), bool (*)(dmx_port_t, int, int, int)>);
static_assert(std::is_same_v<decltype(&dmx_wait_sent), bool (*)(dmx_port_t, TickType_t)>);
static_assert(std::is_same_v<decltype(&dmx_send_num), size_t (*)(dmx_port_t, size_t)>);
static_assert(
    std::is_same_v<decltype(&dmx_set_rx_ready_callback), bool (*)(dmx_port_t, dmx_rx_ready_callback_t, void *)>);

class DMXHost : public ::testing::Test {
 protected:
  void SetUp() override {
    this->previous_component_ = App.get_current_component();
    this->previous_source_ = App.get_current_source();
    this->previous_tick_ = App.get_loop_component_start_time();
    this->previous_wake_ = g_wake_requested.load();
    ASSERT_EQ(internal::g_wake_socket_fd, -1) << "DMX host tests require an uninitialized wake socket";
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
    dmx_set_rx_ready_callback(dmx_test::callback_port, nullptr, nullptr);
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

TEST_F(DMXHost, SelectionChangeUsesCachedChannelWithoutFrame) {
  DMXComponent component;
  sensor::Sensor selected;
  TestNumber number;
  number.publish_state(1);
  component.register_dynamic_channel_sensor(&number, &selected);
  component.setup();
  this->frame({10, 20});
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(selected.state, 10);
  number.publish_state(2);
  this->tick(component, millis());
  EXPECT_FLOAT_EQ(selected.state, 20);
}

TEST_F(DMXHost, RegisteredCallbackWakesHostAndCanBeRemoved) {
  DMXComponent component;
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

TEST_F(DMXHost, TransmitRespectsIntervalAndRetriesBusyWithoutLosingChanges) {
  DMXComponent component;
  component.set_mode(DMXMode::DMX_MODE_TX);
  component.set_tx_interval(25);
  component.set_slot(1, 42);
  this->tick(component, 24);
  EXPECT_EQ(dmx_test::sent, 0);
  dmx_test::busy = true;
  this->tick(component, 25);
  EXPECT_EQ(dmx_test::wait_ticks, 0);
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
}  // namespace esphome::dmx::testing
#endif
