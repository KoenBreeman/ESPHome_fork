#pragma once

#ifdef USE_DMX_RDM_IDENTIFY_AUTOMATION
#include "dmx.h"
#include "esphome/core/automation.h"
#include "esphome/core/log.h"

#ifndef ESP_DMX_V51_CONTROLS
#error "RDM Identify automation requires an ESP-DMX component with ESP_DMX_ENABLE_V51_CONTROLS"
#endif

namespace esphome::dmx {

struct DMXIdentifyRequest {
  DMXComponent *parent;
  v51_identify_op_id_t identity;
};

class DMXIdentifyTrigger : public Trigger<bool, DMXIdentifyRequest> {
 public:
  DMXIdentifyTrigger(DMXComponent *parent, bool require_inline_confirmation)
      : parent_(parent), require_inline_confirmation_(require_inline_confirmation) {}
  static DMXComponent::IdentifyResult execute(void *context, const v51_identify_op_t &work) {
    auto *trigger = static_cast<DMXIdentifyTrigger *>(context);
    trigger->trigger(work.active, {trigger->parent_, work.identity});
    if (trigger->require_inline_confirmation_ &&
        trigger->parent_->confirm_rdm_identify_action(work.identity, V51_IDENTIFY_RESULT_UNCERTAIN))
      ESP_LOGW("dmx", "RDM: Identify automation returned without confirming");
    return DMXComponent::IdentifyResult::DEFERRED;
  }
  static void stop(void *context) { static_cast<DMXIdentifyTrigger *>(context)->stop_action(); }

 private:
  DMXComponent *parent_;
  bool require_inline_confirmation_;
};

template<size_t N> class DMXIdentifyAutomationOwner {
 public:
  void set_target(size_t index, uint16_t sd, DMXIdentifyTrigger *trigger) {
    this->members_[index].sd = sd;
    this->actions_[index] = {sd, trigger, DMXIdentifyTrigger::execute, DMXIdentifyTrigger::stop};
  }

  void install(DMXComponent *parent, uint32_t response_delay_ms, bool enable_timeout) {
    this->binding_.response_delay_ms = response_delay_ms;
    if (!v51_identify_ops_init(&this->operations_, this->slots_, N, 1) ||
        !v51_identify_bank_init(&this->bank_, this->members_, N) ||
        !parent->set_rdm_identify(&this->binding_, this->actions_, N, enable_timeout)) {
      ESP_LOGE("dmx", "RDM: could not configure Identify automation owner");
      parent->mark_failed();
    }
  }

 private:
  v51_identify_op_t slots_[N]{};
  v51_identify_member_t members_[N]{};
  DMXComponent::IdentifyAction actions_[N]{};
  v51_identify_ops_t operations_{};
  v51_identify_bank_t bank_{};
  v51_identify_binding_t binding_{&this->operations_, &this->bank_, 0};
};

template<typename... Ts> class DMXIdentifyConfirmAction : public Action<Ts...> {
 public:
  explicit DMXIdentifyConfirmAction(DMXComponent *parent) : parent_(parent) {}
  TEMPLATABLE_VALUE(DMXIdentifyRequest, request)
  void set_result(v51_identify_result_t result) { this->result_ = result; }
  void set_rollback(bool rollback) { this->rollback_ = rollback; }

  void play(const Ts &...x) override {
    const auto request = this->request_.value(x...);
    const bool ok = request.parent == this->parent_ &&
                    (this->rollback_ ? this->parent_->confirm_rdm_identify_rollback(request.identity) :
                                       this->parent_->confirm_rdm_identify_action(request.identity, this->result_));
    if (!ok)
      ESP_LOGW("dmx", "RDM: Identify confirmation not accepted for sub-device %u",
               static_cast<unsigned>(request.identity.sub_device));
  }

 private:
  DMXComponent *parent_;
  v51_identify_result_t result_{V51_IDENTIFY_RESULT_UNCERTAIN};
  bool rollback_{false};
};

}  // namespace esphome::dmx
#endif
