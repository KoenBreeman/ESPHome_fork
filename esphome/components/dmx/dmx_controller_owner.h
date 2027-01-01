#pragma once
#ifdef ESP_DMX_V51_OWNER
#include "rdm/v51/native_session.h"
#include "rdm/v51/native_controller.h"
#include "rdm/v51/rdm_v51_owner.h"

#ifdef ESP_DMX_V54_ROUTE
#include "rdm/v54/rdm_v54_route.h"
#include "rdm/v54/rdm_v54_pinned.h"
#include <algorithm>
#endif

namespace esphome::dmx {
// Optional port-local owner. Explicit application binding ONLY; not created
// by legacy TX, autonomous TX or responder mode. No task or parallel queue.
// Existing DMX TX owner must run due DMX first and supply measured slack/cost.
// Storage and callbacks must outlive the owner and all active transactions.
class DMXControllerOwner {
 public:
  DMXControllerOwner() = default;
  DMXControllerOwner(const DMXControllerOwner &) = delete;
  DMXControllerOwner &operator=(const DMXControllerOwner &) = delete;

  bool init(dmx_port_t port, v51_tx_slot_t *slots, size_t count,
            v51_owner_entry_t *entries, size_t capacity,
            rdm_raw_reply_t *workspace, const v51_native_controller_ops_t &ops) {
    if (this->initialized_ || !workspace || !ops.clock_us || !ops.validate ||
        !ops.queue_sink || !ops.correlate)
      return false;
    if (!v51_owner_init(&this->owner_, slots, count, entries, capacity))
      return false;
    this->port_ = port;
    this->workspace_ = workspace;
    this->ops_ = ops;
    this->initialized_ = true;
    return true;
  }
  v51_owner_t *state() { return this->initialized_ ? &this->owner_ : nullptr; }
  bool owns(dmx_port_t port) const { return this->initialized_ && this->port_ == port; }
  bool quiescent() const {
    if (!this->initialized_ || this->owner_.scanning || this->owner_.tx.in_flight)
      return false;
    for (size_t i = 0; i < this->owner_.tx.count; ++i)
      if (this->owner_.tx.slots[i].state != V51_FREE)
        return false;
    return true;
  }


#ifdef ESP_DMX_V54_ROUTE
  template<typename Provider> struct RouteCompletion {
    Provider &provider;
    bool (*proof)(void *, const v51_tx_slot_t &);
    void *proof_ctx;
    static bool publish(void *ctx, uint64_t generation, uint16_t endpoint, const v51_tx_slot_t *slot) {
      return static_cast<RouteCompletion *>(ctx)->provider.publish(generation, endpoint, *slot);
    }
    static bool reconcile(void *ctx, const v51_tx_slot_t *slot) {
      auto &self = *static_cast<RouteCompletion *>(ctx);
      return self.proof && self.proof(self.proof_ctx, *slot);
    }
  };

  // The product holds the endpoint binding and inventory pin through admission.
  // Call between scan completion and the next scan in the application task.
  // Never do the sort in the downstream service window. The product supplies
  // separate scratch and stable storage. A busy pin permits retry after TX.
  bool publish_scan(dmx_port_t downstream, uint16_t endpoint, v54_pinned_t &inventory,
                    uint64_t *scratch, size_t capacity) {
    auto *owner = this->state();
    if (!this->owns(downstream) || !owner || !owner->generation || owner->scanning ||
        !owner->full || owner->scan.state != V51_DISC_DONE || !scratch ||
        scratch == inventory.storage)
      return false;
    size_t count = 0;
    for (size_t i = 0; i < owner->capacity; ++i) {
      const auto &entry = owner->entries[i];
      if (!entry.present || entry.seen_generation != owner->generation)
        continue;
      if (count == capacity || count == inventory.capacity)
        return false;
      scratch[count++] = entry.uid;
    }
    std::sort(scratch, scratch + count);
    return v54_publish_inventory(&inventory, endpoint, scratch, count);
  }

  bool route(dmx_port_t downstream, const v54_view_t &view, uint64_t generation,
             uint16_t endpoint, const v51_tx_request_t &request, uint8_t wanted, uint64_t &id) {
    if (!this->owns(downstream) || this->owner_.scanning)
      return false;
    struct Admission {
      DMXControllerOwner *controller;
      const v51_tx_request_t *request;
      uint8_t wanted;
      uint64_t *id;
    } admission{this, &request, wanted, &id};
    return v54_route(&view, generation, endpoint, request.uid, &admission,
                     [](void *, uint64_t, uint16_t, uint64_t, void *transaction) {
                       auto &a = *static_cast<Admission *>(transaction);
                       auto &ops = a.controller->ops_;
                       return v51_owner_submit(a.controller->state(), a.request, a.wanted,
                                               ops.clock_us(ops.ctx), a.id);
                     }, this);
  }

  // Same serialized task as service(). A stale completion is retired without
  // publishing into the replacement endpoint. Quarantine requires explicit
  // reconciliation through the existing transaction engine.
  template<typename Provider>
  bool collect_route(uint64_t id, const v54_view_t &view, uint64_t generation,
                     uint16_t endpoint, Provider &provider,
                     bool (*proof)(void *, const v51_tx_slot_t &) = nullptr,
                     void *proof_ctx = nullptr) {
    auto *state = this->state();
    if (!state)
      return false;
    using Completion = RouteCompletion<Provider>;
    Completion completion{provider, proof, proof_ctx};
    return v54_collect_route_result(&state->tx, id, &view, generation, endpoint,
                                    Completion::publish, &completion, Completion::reconcile, &completion);
  }
#endif

  // At most one physical RDM action. A closed gate also services transaction
  // deadlines using zero slack; it cannot start a send.
  bool service(uint64_t slack_us, uint64_t discovery_cost_us, bool gate_open) {
    if (!this->initialized_)
      return false;
    if (!gate_open)
      slack_us = 0;
    if (this->owner_.scanning) {
      bool ran = rdm_v51_discover_step(this->port_, &this->owner_.scan,
          slack_us, discovery_cost_us, this->ops_.clock_us, this->ops_.ctx);
      v51_owner_scan_finish(&this->owner_);
      return ran;
    }
    v51_tx_action_t action{};
    if (!v51_tx_take(&this->owner_.tx, this->ops_.clock_us(this->ops_.ctx), slack_us, &action))
      return false;
    return v51_native_execute(this->port_, &this->owner_.tx, &action, this->workspace_, &this->ops_);
  }

 private:
  v51_owner_t owner_{};
  dmx_port_t port_{};
  rdm_raw_reply_t *workspace_{nullptr};
  v51_native_controller_ops_t ops_{};
  bool initialized_{false};
};
}  // namespace esphome::dmx
#endif
