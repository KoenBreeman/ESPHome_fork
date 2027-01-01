#pragma once
#if defined(USE_DMX_RDM_CONTROLLER) && !defined(ESP_DMX_V51_OWNER)
#error "rdm_controller requires ESP_DMX_V51_OWNER candidate"
#endif
#ifdef USE_DMX_RDM_CONTROLLER
#include <esp_timer.h>
#include "esphome/core/log.h"
#include <cmath>
#include <memory>
#include <new>
#include <vector>
#include "dmx_static_rdm_entity.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif

namespace esphome::dmx {
class DMXRdmBinding {
 public:
  virtual ~DMXRdmBinding()=default;
  void configure(uint64_t uid,uint16_t sd,uint32_t period,uint8_t immediate_get_retries=0){
    uid_=uid;sd_=sd;period_us_=uint64_t(period)*1000;immediate_get_retries_=immediate_get_retries;
  }
  using DeferredAdmission=bool (*)(void *,uint64_t,uint16_t,uint16_t);
  bool bind(v51_owner_t *owner,uint32_t cost,uint32_t timeout,
            uint32_t max_requests=1,uint32_t poll_interval_us=1000,
            DeferredAdmission admit=nullptr,void *ctx=nullptr){
    if(ready_)return false;
    timeout_us_=uint64_t(timeout)*1000;
    v51_tx_request_t q{};q.uid=uid_;q.sd=sd_;q.pid=pid();q.cc=0x20;
    q.result_capacity=2;q.wire_cost_us=cost;q.poll_interval_us=1000;
    // Default YAML remains immediate-only. Product admission is per binding.
    q.max_requests=1;
    const bool deferred=admit&&admit(ctx,uid_,sd_,q.pid);
    if(deferred&&immediate_get_retries_)return false;
    if(deferred){
      q.max_requests=max_requests;q.poll_interval_us=poll_interval_us;
    }else if(immediate_get_retries_){
      q.max_requests=1u+immediate_get_retries_;
    }
    if(!binding_.bind(owner,q,publish_,status_,this,immediate_get_retries_))return false;
    if(writable()){
      q.cc=0x30;
      if(immediate_get_retries_)q.max_requests=1;
      if(!binding_.bind_write(q))return false;
    }
    ready_=true;return true;
  }
#ifdef ESP_DMX_V54_ROUTE
  template<class Controller> bool bind_downstream(Controller *controller) {
    if (writable())
      return true;
    return binding_.bind_route(controller,
        [](void *ctx, const v51_tx_request_t &request, uint8_t wanted, uint64_t &id) {
          return static_cast<Controller *>(ctx)->submit_inventory_get(request, wanted, id);
        },
        [](void *ctx) { static_cast<Controller *>(ctx)->retire_inventory_get(); });
  }
#endif
#ifdef USE_SENSOR
  void set_terminal_sensor(sensor::Sensor *sensor) {
    if (!ready_)
      terminal_sensor_ = sensor;
  }
#endif
  void service(uint64_t now){
    if(!ready_)return;
    if(binding_.pending()){
      const auto state=binding_.state();
      if (state > V51_OK) {
        if (state != status_value_)
          ESP_LOGW("dmx.rdm","Static RDM transaction ended: %u",static_cast<unsigned>(state));
        terminal_(state);
        unavailable_();
      }
      binding_.collect();
      if(binding_.pending())return;
    }
    if(binding_.readback_required()||now>=next_us_){
      next_us_=now+period_us_;
      if (!binding_.request(now, now + timeout_us_))
        unavailable_();
    }
  }
  v51_tx_state_t last_status()const{return status_value_;}
  using Reconciliation=DMXStaticRdmEntity<1,2>::Reconciliation;
  using VerifyReconciliation=DMXStaticRdmEntity<1,2>::VerifyReconciliation;
  uint64_t reconciliation_id()const{return binding_.reconciliation_id();}
  // Explicit application-only operation. No automatic YAML or timer escape.
  bool reconcile(uint64_t id,VerifyReconciliation verify,void *ctx){
    return ready_&&binding_.reconcile(id,verify,ctx);
  }
 protected:
  // Keep the last confirmed value of writable entities for reconciliation.
  virtual void unavailable_() {}
  virtual uint16_t pid()const=0;
  virtual bool writable()const{return false;}
  virtual void publish_bytes(const uint8_t *,size_t)=0;
  bool write(const uint8_t *pd,size_t n){
    uint64_t now=esp_timer_get_time();
    if(!ready_||!binding_.write(pd,n,now,now+timeout_us_)){
      status_value_=V51_BUDGET;ESP_LOGW("dmx.rdm","Static RDM write not admitted");return false;
    }
    return true;
  }
  static bool address(const uint8_t *pd,size_t n,uint16_t &out){
    if(n!=2)return false;
    uint16_t value=uint16_t(pd[0])<<8|pd[1];
    if(!value||value>512)return false;
    out=value;return true;
  }
 private:
  static void publish_(void *ctx,const uint8_t *pd,size_t n){static_cast<DMXRdmBinding*>(ctx)->publish_bytes(pd,n);}
  static void status_(void *ctx, v51_tx_state_t state) {
    static_cast<DMXRdmBinding *>(ctx)->terminal_(state);
  }
  void terminal_(v51_tx_state_t state) {
    status_value_ = state;
#ifdef USE_SENSOR
    if (terminal_sensor_ && state >= V51_OK && last_published_ != state) {
      last_published_ = state;
      terminal_sensor_->publish_state(static_cast<float>(state));
    }
#endif
  }
#ifdef USE_SENSOR
  sensor::Sensor *terminal_sensor_{nullptr};
  v51_tx_state_t last_published_{V51_FREE};
#endif
  DMXStaticRdmEntity<1,2> binding_;
  uint64_t uid_{0},period_us_{1000000},timeout_us_{100000},next_us_{0};
  uint16_t sd_{0};
  bool ready_{false};
  uint8_t immediate_get_retries_{0};
  v51_tx_state_t status_value_{V51_FREE};
};
#ifdef USE_SENSOR
class DMXRdmReadSensor : public sensor::Sensor, public DMXRdmBinding {
 protected:
  void unavailable_() override {
    if (!unavailable_sent_) {
      unavailable_sent_ = true;
      this->publish_state(NAN);
    }
  }
  void report_(uint16_t value) {
    unavailable_sent_ = false;
    this->publish_state(value);
  }

 private:
  bool unavailable_sent_{false};
};

class DMXRdmAddressSensor : public DMXRdmReadSensor {
 protected:
  uint16_t pid() const override { return 0x00f0; }
  void publish_bytes(const uint8_t *pd, size_t n) override {
    uint16_t value;
    if (address(pd, n, value))
      report_(value);
    else
      unavailable_();
  }
};

class DMXRdmPersonalitySensor : public DMXRdmReadSensor {
 protected:
  uint16_t pid() const override { return 0x00e0; }
  void publish_bytes(const uint8_t *pd, size_t n) override {
    if (valid(pd, n))
      report_(pd[0]);
    else
      unavailable_();
  }

 public:
  static bool valid(const uint8_t *pd, size_t n) {
    return pd && n == 2 && pd[0] && pd[0] <= pd[1];
  }
};
#endif
#ifdef USE_NUMBER
class DMXRdmAddressNumber : public number::Number,public DMXRdmBinding {
 protected:
  uint16_t pid()const override{return 0x00f0;}
  bool writable()const override{return true;}
  void publish_bytes(const uint8_t *pd,size_t n)override{
    uint16_t value;if(address(pd,n,value))this->publish_state(value);
  }
  void control(float value)override{
    if(!std::isfinite(value)||value<1||value>512||std::floor(value)!=value)return;
    const auto v=static_cast<uint16_t>(value);
    uint8_t pd[]={static_cast<uint8_t>(v>>8),static_cast<uint8_t>(v)};
    this->write(pd,2);
  }
};
#endif
#ifdef USE_SWITCH
class DMXRdmIdentifySwitch : public switch_::Switch,public DMXRdmBinding {
 protected:
  uint16_t pid()const override{return 0x1000;}
  bool writable()const override{return true;}
  void publish_bytes(const uint8_t *pd,size_t n)override{
    if(n==1&&pd[0]<=1)this->publish_state(pd[0]!=0);
  }
  void write_state(bool state)override{uint8_t pd=state?1:0;this->write(&pd,1);}
};
#endif
class DMXStaticController {
 public:
  void configure(uint16_t inventory,uint8_t slots,uint32_t cost,uint32_t discovery_cost,
                 uint32_t timeout,uint32_t scan_timeout,uint32_t scan_budget){
    capacity_=inventory;slot_count_=slots;cost_=cost;discovery_cost_=discovery_cost;timeout_=timeout;
    scan_timeout_=scan_timeout;scan_budget_=scan_budget;
  }
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
  void configure_inventory(uint16_t endpoint, sensor::Sensor *counter) {
    if (!start_attempted_) {
      endpoint_ = endpoint;
      counter_ = counter;
    }
  }
  // One upstream continuation owns this ticket and its result buffer until
  // collection succeeds. All calls run on the controller application task.
  struct GatewayTicket {
    GatewayTicket() = default;
    GatewayTicket(const GatewayTicket &) = delete;
    GatewayTicket &operator=(const GatewayTicket &) = delete;
    bool pending() const { return route.owner != nullptr; }

   private:
    friend class DMXStaticController;
    v54_route_ticket_t route{};
  };

  bool dispatch_gateway(uint16_t endpoint, const v51_tx_request_t &request,
                        uint8_t wanted, GatewayTicket &ticket) {
    if (gateway_closed_ || endpoint != endpoint_ || !counter_ || !started_ || !owner_.owns(downstream_))
      return false;
    return v54_admit_route(&ticket.route, owner_.state(), &inventory_, published_scan_, endpoint, &request,
                           wanted, clock_(nullptr));
  }

  // Cancellation is an engine request. In-flight SET may need reconciliation.
  // Keep the pin and caller buffer until the terminal result is consumed.
  bool cancel_gateway(GatewayTicket &ticket) {
    return ticket.route.inventory == &inventory_ && v54_cancel_route(&ticket.route);
  }

  template<typename Provider> bool collect_gateway(GatewayTicket &ticket, Provider &provider,
      bool (*proof)(void *, const v51_tx_slot_t &) = nullptr, void *proof_ctx = nullptr) {
    if (ticket.route.inventory != &inventory_)
      return false;
    using Completion = DMXControllerOwner::RouteCompletion<Provider>;
    Completion completion{provider, proof, proof_ctx};
    return v54_collect_route(&ticket.route, Completion::publish, &completion, Completion::reconcile, &completion);
  }

  // The upstream handler owns the decoded request and the continuation.
  // Admit only GETs already implemented by the static reply validator.
  struct GatewayRead {
    GatewayTicket ticket;
    uint8_t bytes[2]{};
    uint64_t upstream_token{0};
  };

  bool admit_read(GatewayRead &read, uint64_t token, uint16_t endpoint,
                  const v51_tx_request_t &request) {
    if (!token || read.ticket.pending() || request.cc != 0x20 || request.pdl ||
        request.last_replay || request.allow_overflow || request.vendor_contract ||
        (request.pid != 0x00e0 && request.pid != 0x00f0 && request.pid != 0x1000))
      return false;
    auto downstream = request;
    downstream.result = read.bytes;
    downstream.result_capacity = sizeof(read.bytes);
    if (!dispatch_gateway(endpoint, downstream, 0, read.ticket))
      return false;
    read.upstream_token = token;
    return true;
  }

  // The existing upstream response owner synchronously copies the bytes on
  // acceptance. A busy sink retains the original ticket, result and lease.
  template<class Sink> bool publish_read(GatewayRead &read, Sink &sink,
      bool (*proof)(void *, const v51_tx_slot_t &) = nullptr, void *proof_ctx = nullptr) {
    struct Terminal {
      GatewayRead &read;
      Sink &sink;
      bool publish(uint64_t generation, uint16_t endpoint, const v51_tx_slot_t &slot) {
        const size_t size = slot.state == V51_OK ? slot.length : 0;
        if (size > sizeof(read.bytes) || slot.request.result != read.bytes)
          return false;
        return sink.complete(read.upstream_token, generation, endpoint, slot.request.uid,
                             slot.request.pid, slot.request.sd, slot.state, slot.nack,
                             read.bytes, size);
      }
    } terminal{read, sink};
    if (!collect_gateway(read.ticket, terminal, proof, proof_ctx))
      return false;
    read.upstream_token = 0;
    return true;
  }

  using ReadCompletion = bool (*)(void *, uint64_t, uint64_t, uint16_t, uint64_t, uint16_t, uint16_t,
                                  v51_tx_state_t, uint16_t, const uint8_t *, size_t);
  // The ingress owns this storage and its callback until completion or
  // explicit reconciliation. At most one ingress is scheduled per controller.
  struct GatewayIngress {
    bool pending() const { return read.ticket.pending(); }

   private:
    friend class DMXStaticController;
    GatewayRead read;
    ReadCompletion complete{nullptr};
    void *context{nullptr};
    uint64_t last_token{0};
    bool terminal_seen{false};
    bool reported{false};
  };

  bool forward_read(GatewayIngress &ingress, uint64_t token, uint16_t endpoint, uint64_t uid,
                    uint16_t sub_device, uint16_t pid, ReadCompletion complete, void *ctx) {
    if (active_ingress_ || gateway_closed_ || token <= ingress.last_token || !complete)
      return false;
    v51_tx_request_t request{};
    request.uid = uid;
    request.sd = sub_device;
    request.pid = pid;
    request.cc = 0x20;
    request.wire_cost_us = cost_;
    request.deadline_us = clock_(nullptr) + uint64_t(timeout_) * 1000;
    request.poll_interval_us = 1000;
    request.max_requests = 1;
    if (!admit_read(ingress.read, token, endpoint, request))
      return false;
    ingress.complete = complete;
    ingress.context = ctx;
    ingress.last_token = token;
    ingress.terminal_seen = false;
    ingress.reported = false;
    active_ingress_ = &ingress;
    return true;
  }

  bool cancel_forwarded_read(GatewayIngress &ingress, uint64_t token) {
    return active_ingress_ == &ingress && token == ingress.read.upstream_token && cancel_gateway(ingress.read.ticket);
  }

  bool complete_forwarded_read(GatewayIngress &ingress, uint64_t token,
      bool (*proof)(void *, const v51_tx_slot_t &) = nullptr, void *proof_ctx = nullptr) {
    if (active_ingress_ != &ingress || token != ingress.read.upstream_token)
      return false;
    struct Sink {
      GatewayIngress &ingress;
      bool complete(uint64_t token, uint64_t generation, uint16_t endpoint, uint64_t uid, uint16_t pid,
                    uint16_t sub_device, v51_tx_state_t state, uint16_t nack, const uint8_t *pd, size_t size) {
        return ingress.reported ||
               ingress.complete(ingress.context, token, generation, endpoint, uid, pid, sub_device, state, nack, pd, size);
      }
    } sink{ingress};
    if (!publish_read(ingress.read, sink, proof, proof_ctx))
      return false;
    active_ingress_ = nullptr;
    return true;
  }

  void close_gateway() {
    gateway_closed_ = true;
    if (auto *ingress = active_ingress_) {
      cancel_forwarded_read(*ingress, ingress->read.upstream_token);
      service_ingress_();
    }
  }

  // Static read entities reuse the existing application collector and slot.
  bool submit_inventory_get(const v51_tx_request_t &request, uint8_t wanted, uint64_t &id) {
    const auto *view = pin_inventory();
    if (!view)
      return false;
    if (owner_.route(downstream_, *view, view->generation, endpoint_, request, wanted, id))
      return true;
    release_inventory(view->generation);
    return false;
  }
  void retire_inventory_get() { release_inventory(inventory_.view.generation); }

  const v54_view_t *pin_inventory() {
    return !gateway_closed_ && started_ && published_scan_ == owner_.state()->generation && !owner_.state()->scanning
               ? v54_pin_inventory(&inventory_) : nullptr;
  }
  bool release_inventory(uint64_t generation) {
    return v54_unpin_inventory(&inventory_, generation);
  }
#endif
  void add(DMXRdmBinding *entity){entities_.push_back(entity);}
  // Product-owned bounded synchronous callbacks, configured once before start.
  // correlate must independently prove causality for the original request,
  // not simply compare UID/PID/SD/CC, message count or request timing.
  struct DeferredOps {
    void *ctx;
    DMXRdmBinding::DeferredAdmission admit;
    bool (*validate)(void *,const v51_tx_reply_t *);
    bool (*sink)(void *,const v51_tx_reply_t *);
    bool (*correlate)(void *,const v51_tx_slot_t *,const v51_tx_action_t *,const v51_tx_reply_t *);
  };
  bool enable_deferred(const DeferredOps &ops,uint32_t max_requests,uint32_t poll_interval_us){
    if(start_attempted_||deferred_.admit||!ops.admit||!ops.validate||!ops.sink||!ops.correlate||
       max_requests<2||max_requests>16||poll_interval_us<1000||poll_interval_us>10000000u)return false;
    deferred_=ops;max_requests_=max_requests;poll_interval_us_=poll_interval_us;return true;
  }
  bool start(dmx_port_t port){
    if(start_attempted_||!capacity_||!slot_count_||slot_count_>16||!cost_||!discovery_cost_||entities_.empty())return false;
    start_attempted_=true;
    entries_.reset(new(std::nothrow) v51_owner_entry_t[capacity_]);
    slots_.reset(new(std::nothrow) v51_tx_slot_t[slot_count_]);
    if(!entries_||!slots_)return false;
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
    if (counter_) {
      if (!v54_endpoint_valid(endpoint_))
        return false;
      storage_.reset(new (std::nothrow) uint64_t[capacity_]);
      scratch_.reset(new (std::nothrow) uint64_t[capacity_]);
      if (!storage_ || !scratch_)
        return false;
      inventory_.storage = storage_.get();
      inventory_.capacity = capacity_;
      downstream_ = port;
    }
#endif
    v51_native_controller_ops_t ops{};
    ops.ctx=this;ops.clock_us=clock_;ops.validate=validate_;ops.queue_sink=queue_;ops.correlate=correlate_;
    if(!owner_.init(port,slots_.get(),slot_count_,entries_.get(),capacity_,&reply_,ops))return false;
    if(stats_&&!v51_tx_attach_stats(&owner_.state()->tx,stats_))return false;
    for(auto *entity:entities_)if(!entity||!entity->bind(owner_.state(),cost_,timeout_,max_requests_,poll_interval_us_,deferred_.admit,deferred_.ctx))return false;
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
    if (counter_)
      for (auto *entity : entities_)
        if (!entity->bind_downstream(this))
          return false;
#endif
    started_=true;return true;
  }
  bool scan(){
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
    // A held upstream page can outlive all downstream transactions. Do not
    // advance the owner's generation until that continuation has retired.
    if (gateway_closed_ || inventory_.pins)
      return false;
#endif
    uint64_t now=clock_(nullptr);
    return started_&&v51_owner_scan_begin(owner_.state(),stack_,49,true,now,
      now+uint64_t(scan_timeout_)*1000,scan_budget_);
  }
  void service(){
    if(!started_||owner_.state()->scanning||entities_.empty())return;
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
    if (gateway_closed_)
      return;
    service_ingress_();
    if (gateway_closed_)
      return;
    if (counter_ && published_scan_ != owner_.state()->generation &&
        owner_.state()->scan.state == V51_DISC_DONE && !inventory_.pins) {
      // Mark once before callbacks, including a rejected malformed inventory.
      published_scan_ = owner_.state()->generation;
      if (owner_.publish_scan(downstream_, endpoint_, inventory_, scratch_.get(), capacity_)) {
        counter_->publish_state(static_cast<float>(inventory_.view.responders.count));
      } else {
        published_scan_ = 0;
        counter_->publish_state(NAN);
      }
    }
#endif
    entities_[cursor_]->service(clock_(nullptr));
    cursor_=(cursor_+1)%entities_.size();
  }
  DMXControllerOwner *owner(){return &owner_;}
  bool set_transaction_stats(v51_tx_stats_t *stats){
    if(start_attempted_||!stats)return false;
    stats_=stats;return true;
  }
  static bool window(void *ctx,uint64_t *slack,uint64_t *cost){
    auto *s=static_cast<DMXStaticController*>(ctx);
    *slack=UINT64_MAX;*cost=s->discovery_cost_;
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
    if (s->gateway_closed_)
      return false;
#endif
    return s->started_;
  }
 private:
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
  void service_ingress_() {
    auto *ingress = active_ingress_;
    if (!ingress || ingress->terminal_seen)
      return;
    auto &ticket = ingress->read.ticket.route;
    if (ticket.collecting)
      return;
    const auto *slot = v51_tx_find(&owner_.state()->tx, ticket.id);
    if (!slot || slot->state < V51_OK)
      return;
    // Busy sinks and quarantined slots are retried only by the ingress owner.
    ingress->terminal_seen = true;
    if (slot->quarantine) {
      // Report terminal failure without claiming reconciliation or retiring the pin.
      ticket.collecting = true;
      ingress->reported = ingress->complete(ingress->context, ingress->read.upstream_token, ticket.generation,
                                              endpoint_, slot->request.uid, slot->request.pid, slot->request.sd,
                                              slot->state, slot->nack, nullptr, 0);
      ticket.collecting = false;
      return;
    }
    complete_forwarded_read(*ingress, ingress->read.upstream_token);
  }
#endif
  static uint64_t clock_(void*){return static_cast<uint64_t>(esp_timer_get_time());}
  static bool validate_(void *ctx,const v51_tx_action_t *a,const v51_tx_reply_t *r){
    if(a->poll){
      auto &self=*static_cast<DMXStaticController*>(ctx);
      auto *owner=self.owner_.state();
      const auto *slot=owner?v51_tx_find(&owner->tx,a->id):nullptr;
      if(slot&&r->uid==slot->request.uid&&r->pid==slot->request.pid&&
         r->sd==slot->request.sd&&r->cc==slot->request.cc+1){
        v51_tx_action_t original{};
        original.pid=slot->request.pid;original.cc=slot->request.cc;
        if(!validate_(ctx,&original,r))return false;
      }
      return self.deferred_.validate&&self.deferred_.validate(self.deferred_.ctx,r);
    }
    if(r->response_type!=0)return true; // engine handles NACK/timer
    if(a->cc==0x30)return r->pdl==0;
#ifdef USE_SENSOR
    if (a->pid == 0x00e0)
      return DMXRdmPersonalitySensor::valid(r->pd, r->pdl);
#endif
    if(a->pid==0x1000)return r->pdl==1&&r->pd&&r->pd[0]<=1;
    if(a->pid==0x00f0&&r->pdl==2&&r->pd){
      uint16_t v=uint16_t(r->pd[0])<<8|r->pd[1];return (v>=1&&v<=512)||v==0xffff;
    }
    return false;
  }
  static bool queue_(void *ctx,const v51_tx_reply_t *r){
    auto &self=*static_cast<DMXStaticController*>(ctx);
    return self.deferred_.sink&&self.deferred_.sink(self.deferred_.ctx,r);
  }
  static bool correlate_(void *ctx,const v51_tx_action_t *a,const v51_tx_reply_t *r){
    auto &self=*static_cast<DMXStaticController*>(ctx);
    if(!a->poll||!self.deferred_.correlate||!r->wire_valid||!r->payload_valid||!r->queue_accepted)return false;
    auto *owner=self.owner_.state();
    const auto *slot=owner?v51_tx_find(&owner->tx,a->id):nullptr;
    if(!slot||slot->state!=V51_IN_FLIGHT||slot->previous!=V51_DEFERRED||
       owner->tx.in_flight!=a->ticket||r->ticket!=a->ticket||
       r->uid!=slot->request.uid||r->pid!=slot->request.pid||r->sd!=slot->request.sd||
       r->cc!=slot->request.cc+1)return false;
    v51_tx_action_t original{};
    original.pid=slot->request.pid;original.cc=slot->request.cc;
    if(!validate_(ctx,&original,r))return false;
    return self.deferred_.correlate(self.deferred_.ctx,slot,a,r);
  }
  DeferredOps deferred_{};
  uint32_t max_requests_{1},poll_interval_us_{1000};
#if defined(ESP_DMX_V54_ROUTE) && defined(USE_SENSOR)
  sensor::Sensor *counter_{nullptr};
  GatewayIngress *active_ingress_{nullptr};
  bool gateway_closed_{false};
  uint16_t endpoint_{0};
  dmx_port_t downstream_{};
  uint64_t published_scan_{0};
  v54_pinned_t inventory_{};
  std::unique_ptr<uint64_t[]> scratch_, storage_;
#endif
  DMXControllerOwner owner_;
  v51_tx_stats_t *stats_{nullptr};
  std::unique_ptr<v51_owner_entry_t[]> entries_;
  std::unique_ptr<v51_tx_slot_t[]> slots_;
  v51_range_t stack_[49]{};
  rdm_raw_reply_t reply_{};
  std::vector<DMXRdmBinding*> entities_;
  size_t cursor_{0};
  uint16_t capacity_{0};
  uint8_t slot_count_{0};
  uint32_t cost_{0},discovery_cost_{0},timeout_{0},scan_timeout_{0},scan_budget_{0};
  bool started_{false},start_attempted_{false};
};
}
#endif
