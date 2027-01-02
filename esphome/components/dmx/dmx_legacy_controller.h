#pragma once

#include <cstdint>
#include <cstddef>
#include <dmx/include/types.h>
#include <rdm/controller/include/utils.h>
#include <rdm/controller.h>

namespace esphome::dmx {

// Isolated maintenance bus only. Native v5.0 single-transaction transport.
// One owner, one request per service call, no queue polling or automatic retry.
class DMXLegacyController {
 public:
  using Publish = void (*)(void *, bool, uint16_t);
  using Transport = size_t (*)(dmx_port_t, const rdm_request_t *, const char *, void *, size_t, rdm_ack_t *);

  void configure(uint16_t manufacturer, uint32_t device, uint16_t sub_device, uint32_t period,
                 bool address, bool identify, Publish publish, void *ctx) {
    this->uid_ = {manufacturer, device};
    this->sd_ = sub_device;
    this->period_ = period;
    this->enabled_[0] = address;
    this->enabled_[1] = identify;
    this->publish_ = publish;
    this->ctx_ = ctx;
  }

  bool write(bool identify, uint16_t value) {
    const unsigned i = identify ? 1 : 0;
    if (this->fault_ || !this->enabled_[i] || !this->known_[i] || this->phase_ != IDLE ||
        (identify ? value > 1 : value < 1 || value > 512))
      return false;
    this->selected_ = i;
    this->desired_ = value;
    this->phase_ = SET;
    return true;
  }

  bool fault() const { return this->fault_; }

  void service(dmx_port_t port, uint32_t now, Transport send = rdm_send_request) {
    if (this->fault_ || !this->period_ || (!this->enabled_[0] && !this->enabled_[1]) ||
        (this->started_ && uint32_t(now - this->last_) < this->period_))
      return;
    this->started_ = true;
    this->last_ = now;
    if (this->phase_ == IDLE) {
      this->selected_ = this->next_;
      if (!this->enabled_[this->selected_])
        this->selected_ ^= 1;
      this->next_ = this->selected_ ^ 1;
    }
    const bool identify = this->selected_ == 1;
    const bool set = this->phase_ == SET;
    uint16_t word = this->desired_;
    uint8_t byte = static_cast<uint8_t>(word);
    const size_t length = identify ? 1 : 2;
    const char *format = identify ? "b$" : "w$";
    void *data = identify ? static_cast<void *>(&byte) : static_cast<void *>(&word);
    rdm_request_t req{&this->uid_, this->sd_, static_cast<rdm_cc_t>(set ? RDM_CC_SET_COMMAND : RDM_CC_GET_COMMAND),
                      static_cast<rdm_pid_t>(identify ? RDM_PID_IDENTIFY_DEVICE : RDM_PID_DMX_START_ADDRESS),
                      set ? format : nullptr, set ? data : nullptr, set ? length : 0};
    rdm_ack_t ack{};
    const size_t received = send(port, &req, set ? nullptr : format, set ? nullptr : data,
                                 set ? 0 : length, &ack);
    if (ack.err != DMX_OK || ack.type != RDM_RESPONSE_TYPE_ACK || ack.message_count != 0 ||
        ack.src_uid.man_id != this->uid_.man_id || ack.src_uid.dev_id != this->uid_.dev_id ||
        ack.pid != req.pid || ack.sub_device != this->sd_ ||
        ack.cc != (set ? RDM_CC_SET_COMMAND_RESPONSE : RDM_CC_GET_COMMAND_RESPONSE) ||
        ack.pdl != (set ? 0 : length) || received != (set ? 1 : length)) {
      this->fault_ = true;
      return;
    }
    if (set) {
      this->phase_ = READBACK;
      return;
    }
    const uint16_t value = identify ? byte : word;
    if (identify ? value > 1 : value < 1 || value > 512) {
      this->fault_ = true;
      return;
    }
    this->known_[this->selected_] = true;
    if (this->phase_ == READBACK && value != this->desired_)
      this->fault_ = true;
    this->phase_ = IDLE;
    if (this->publish_)
      this->publish_(this->ctx_, identify, value);
  }

 private:
  enum Phase : uint8_t { IDLE, SET, READBACK };
  rdm_uid_t uid_{};
  uint16_t sd_{0}, desired_{0};
  uint32_t period_{0}, last_{0};
  bool enabled_[2]{}, known_[2]{}, started_{false}, fault_{false};
  unsigned selected_{0}, next_{0};
  Phase phase_{IDLE};
  Publish publish_{nullptr};
  void *ctx_{nullptr};
};
}  // namespace esphome::dmx
