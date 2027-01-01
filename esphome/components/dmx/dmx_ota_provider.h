#pragma once
#if defined(ESP_DMX_V53_OTA) && defined(USE_ESP32)
#if defined(ESP_PLATFORM) && defined(USE_OTA_ROLLBACK)
#include <esp_ota_ops.h>
#endif
#include <cstring>
#include "esphome/components/ota/ota_backend_factory.h"
#include "rdm/v53/rdm_v53_transfer.h"
#include "rdm/v53/ftc_upload_owner.h"
#include "rdm/v53/ftc_messages.h"

namespace esphome::dmx {
// Application task only. Product owns durable admission, image authentication
// and boot reconciliation. Never call end() before local activation.
template<typename Product> class DMXOTAProvider {
 public:
  explicit DMXOTAProvider(Product &product) : product_(product) {}
  ~DMXOTAProvider() {
    // Orderly shutdown goes through the journal. Destruction alone cannot
    // prove the outcome, so close flash and leave the reservation quarantined.
    if (backend_ && reserved_)
      quarantine_();
  }
  DMXOTAProvider(const DMXOTAProvider &) = delete;
  DMXOTAProvider &operator=(const DMXOTAProvider &) = delete;

  v53_ops_t ops() {
    return {this, authorize_, begin_, write_, verify_, activate_, abort_};
  }

 private:
  static DMXOTAProvider &self_(void *ctx) { return *static_cast<DMXOTAProvider *>(ctx); }
  // Safe mode owns partition confirmation. The DMX owner only observes
  // IDF state and must also pass its durable authorization contract.
  static bool boot_confirmed_() {
#if defined(ESP_PLATFORM) && defined(USE_OTA_ROLLBACK)
    const auto *running = esp_ota_get_running_partition();
    if (!running || running != esp_ota_get_boot_partition())
      return false;
    esp_ota_img_states_t state{};
    return esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_VALID;
#elif defined(ESP_PLATFORM)
    return false;
#else
    // Native hosts exercise the existing product recovery callback.
    return true;
#endif
  }
  static bool authorize_(void *ctx, const v53_manifest_t *m) {
    auto &p = self_(ctx);
    return boot_confirmed_() && !p.admission_closed_ && m->size && m->size <= SIZE_MAX && !p.backend_ &&
           p.product_.authorize(*m);
  }
  static bool begin_(void *ctx, const v53_manifest_t *m) {
    auto &p = self_(ctx);
    if (!boot_confirmed_() || p.backend_ || p.admission_closed_ || !m->size || m->size > SIZE_MAX)
      return false;
    p.backend_ = ota::make_ota_backend();
    if (!p.backend_)
      return false;
    struct Admission {
      DMXOTAProvider &provider;
      const v53_manifest_t &manifest;
    } admission{p, *m};
    const auto result = p.backend_->begin_with_reservation(m->size, [](void *ctx) {
      auto &a = *static_cast<Admission *>(ctx);
      auto &owner = a.provider;
      owner.reserved_ = owner.product_.reserve_durable(a.manifest);
      owner.admission_closed_ = !owner.reserved_;
      return owner.reserved_;
    }, &admission);
    if (p.admission_closed_)
      p.backend_.reset();  // A possibly durable reservation already parked the lock.
    return result == ota::OTA_RESPONSE_OK;
  }
  static bool write_(void *ctx, uint64_t offset, const uint8_t *data, size_t n) {
    auto &p = self_(ctx);
    uint8_t chunk[231];
    if (!p.backend_ || !p.reserved_ || !data || !n || n > sizeof(chunk))
      return false;
    // The product verifier can release the original receive buffer. Authenticate
    // the same private snapshot consumed synchronously by the OTA backend.
    std::memcpy(chunk, data, n);
    if (!p.product_.authenticate_chunk(offset, chunk, n))
      return false;
    return p.backend_->write(chunk, n) == ota::OTA_RESPONSE_OK;
  }
  static bool verify_(void *ctx, const v53_manifest_t *m) {
    auto &p = self_(ctx);
    return p.backend_ && p.reserved_ && p.product_.verify_image(*m);
  }
  static bool activate_(void *ctx, const v53_manifest_t *m) {
    auto &p = self_(ctx);
    // Activation is terminal even when persistence cannot confirm the
    // boot intent. Keep the existing backend excluded through restart.
    if (!p.backend_ || !p.reserved_)
      return false;
    if (!p.product_.record_activation_intent(*m)) {
      p.quarantine_();
      return false;
    }
    if (p.backend_->end() == ota::OTA_RESPONSE_OK) {
      p.reserved_ = false;
      p.backend_.reset();
      p.admission_closed_ = true;
      return true;
    }
    p.quarantine_();
    return false;
  }
  static bool abort_(void *ctx) {
    auto &p = self_(ctx);
    if (p.admission_closed_)
      return false;
    if (p.backend_)
      p.backend_->abort();
    if (p.reserved_ && !p.product_.record_abort()) {
      p.backend_->hold_update_until_reboot();
      p.backend_.reset();
      p.reserved_ = false;
      p.admission_closed_ = true;
      return false;
    }
    p.reserved_ = false;
    p.backend_.reset();
    return true;
  }
  void quarantine_() {
    backend_->abort();
    backend_->hold_update_until_reboot();
    backend_.reset();
    reserved_ = false;
    admission_closed_ = true;
  }
  Product &product_;
  ota::OTABackendPtr backend_;
  bool reserved_{false};
  bool admission_closed_{false};
};
// One serialized application owner. Authentication is established externally;
// packet fields cannot select a different transfer or principal.
template<typename Product> class DMXUploadSession {
 public:
  explicit DMXUploadSession(Product &product) : provider_(product) {}
  bool init(uint64_t epoch, uint64_t limit, size_t block, v53_recovery_proof_t proof) {
    auto ops = provider_.ops();
    if (!block || block > 224 || !v53_product_init(&state_, &ops, limit, block, epoch, proof))
      return false;
    block_ = block;
    return true;
  }
  struct Progress {
    v53_state_t state;
    uint64_t accepted;
    uint64_t total;
  };

  // Application task only. A stale continuation must not observe another
  // principal's progress. Never expose the image or backend through status.
  bool progress(uint64_t epoch, uint64_t principal, uint64_t id, uint8_t session,
                bool authorized, Progress &out) const {
    v53_status_t status{};
    if (!session || session != session_ || !v53_product_progress(&state_, epoch, principal, id, authorized, &status))
      return false;
    out = {status.state, status.accepted, status.total};
    return true;
  }

  // Local lifecycle hook. An interrupted writer is aborted through the same
  // durable product owner. An ambiguous boot decision requires fresh proof.
  bool shutdown() { return v53_product_close(&state_); }

  bool begin(uint64_t principal, uint8_t session, const v53_manifest_t &manifest, bool gate) {
    if (!session || session == 255 || manifest.size > UINT32_MAX ||
        !v53_product_begin(&state_, state_.epoch, principal, &manifest, gate))
      return false;
    session_ = session;
    return true;
  }
  bool upload(uint64_t epoch, uint64_t principal, uint64_t id, const uint8_t *pd, size_t length, bool gate) {
    return ftc_owner_upload(&state_, epoch, principal, id, session_, block_, pd, length, gate);
  }
  // Admission has already authenticated the transport. Keep the principal
  // and transfer identity supplied by that owner, never derive them from PD.
  bool dispatch_upload(uint64_t epoch, uint64_t principal, uint64_t id, uint16_t pid,
                       uint8_t cc, const uint8_t *pd, size_t length, bool gate) {
    if (pid != FTC_TRANSFER_UPLOAD || cc != 0x30 || !ftc_message_length(pid, cc, length))
      return false;
    return upload(epoch, principal, id, pd, length, gate);
  }
  // The product dispatcher supplies the authenticated identity. Losing the
  // gate leaves cancellation to the local recovery owner.
  bool dispatch_cancel(uint64_t epoch, uint64_t principal, uint64_t id, uint16_t pid,
                       uint8_t cc, const uint8_t *pd, size_t length, bool gate) {
    if (!gate || !pd || pid != FTC_CANCEL || cc != 0x30 || !ftc_message_length(pid, cc, length))
      return false;
    return cancel(epoch, principal, id, pd[0]);
  }
  bool cancel(uint64_t epoch, uint64_t principal, uint64_t id, uint8_t session) {
    return session && session == session_ && v53_product_cancel(&state_, epoch, principal, id);
  }
  bool verify(uint64_t epoch, uint64_t principal, uint64_t id, bool gate) {
    return v53_product_verify(&state_, epoch, principal, id, gate);
  }
  bool activate(uint64_t epoch, uint64_t principal, uint64_t id, bool local, bool gate) {
    return v53_product_activate(&state_, epoch, principal, id, local, gate);
  }
  bool revoke(uint64_t epoch, uint64_t principal, uint64_t id, bool local) {
    return v53_product_revoke(&state_, epoch, principal, id, local);
  }

 private:
  DMXOTAProvider<Product> provider_;
  v53_product_t state_{};
  size_t block_{0};
  uint8_t session_{0};
};
}  // namespace esphome::dmx
#endif
