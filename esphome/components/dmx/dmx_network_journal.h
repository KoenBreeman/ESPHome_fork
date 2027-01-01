#pragma once
#ifdef ESP_DMX_V52_NETWORK_SET
#include "rdm/v52/rdm_v52_owner.h"

namespace esphome::dmx {
// Owner-provided persistent journal, never a second network configuration store.
// Only CLEAN permits new wire registration. UNKNOWN includes corrupt/unreadable.
// The actual owner supplies atomic durable writes, startup recovery and an epoch
// (wire response tokens are only meaningful during the current driver lifetime).
enum class DMXJournalState : uint8_t { CLEAN, RECOVERY_REQUIRED, UNKNOWN };
struct DMXNetworkJournalOps {
  void *ctx;
  DMXJournalState (*load)(void *);
  bool (*begin)(void *, uint64_t, uint16_t, const uint8_t *, size_t);
  bool (*finish)(void *, uint64_t, v52_owner_result_t);
  bool (*clear)(void *, uint64_t);
};

class DMXNetworkJournal {
 public:
  bool init(const DMXNetworkJournalOps &ops) {
    if (this->ready_ || !ops.load || !ops.begin || !ops.finish || !ops.clear ||
        ops.load(ops.ctx) != DMXJournalState::CLEAN)
      return false;
    this->ops_ = ops;
    this->ready_ = true;
    return true;
  }
  bool begin(uint64_t token, uint16_t pid, const uint8_t *pd, size_t n) {
    if (!this->ready_ || this->token_ || !token || !this->ops_.begin(this->ops_.ctx, token, pid, pd, n))
      return false;
    this->token_ = token;
    return true;
  }
  bool finish(uint64_t token, v52_owner_result_t result) {
    if (!token || this->token_ != token || this->finished_ ||
        !this->ops_.finish(this->ops_.ctx, token, result))
      return false;
    this->finished_ = true;
    this->clearable_ = result != V52_OWNER_AMBIGUOUS;
    return true;
  }
  bool clear(uint64_t token) {
    if (!token || this->token_ != token || !this->finished_ || !this->clearable_ ||
        !this->ops_.clear(this->ops_.ctx, token))
      return false;
    this->token_ = 0;
    this->finished_ = this->clearable_ = false;
    return true;
  }
 private:
  DMXNetworkJournalOps ops_{};
  uint64_t token_{0};
  bool ready_{false}, finished_{false}, clearable_{false};
};
}  // namespace esphome::dmx
#endif
