#pragma once
#if defined(ESP_DMX_V52_NETWORK_SET) && defined(USE_ESP32)
#include "dmx_network_journal_nvs.h"
#include "dmx_network_mutation.h"

namespace esphome::dmx {
// Product-owned lifetime. No automatic provisioning, mutation or registration.
// Invoke only before starting the bus, from serialized application context.
class DMXNetworkProduct {
 public:
  bool open(nvs_handle_t handle,const char *key,uint32_t owner_id){
    if(opened_||!owner_id||!nvs_.init(handle,key))return false;
    opened_=store_.init(owner_id,nvs_.storage());return opened_;
  }
  DMXJournalState inspect(DMXNetworkJournalStore::Record &record){
    return store_.inspect(record);
  }
  bool commission(bool locally_authorized){
    return opened_&&!attempted_&&store_.provision(locally_authorized);
  }
  bool recover(uint64_t generation,uint64_t token,DMXNetworkJournalStore::RecoveryProof proof,void *ctx){
    return opened_&&!attempted_&&store_.recover(generation,token,proof,ctx);
  }
  // Returns ops ready for DMXComponent::set_rdm_network_owner. No hub mutation
  // on failure. Caller must keep this instance and all callbacks alive.
  bool prepare(dmx_port_t port,const v52_apply_ops_t &owner,v52_network_ops_t &ops,uint32_t delay_ms){
    constexpr uint16_t set_mask=0x3fd8;
    if(!opened_||attempted_||!ops.acquire||!ops.release||
       !(ops.get_mask&1u)||(ops.get_mask&~V52_GET_MASK)||ops.set_mask||
       !owner.set_mask||(owner.set_mask&~set_mask)||
       ((owner.set_mask&V52_GET_MASK)&~ops.get_mask)||
       ((owner.set_mask&0x0058u)&&!(owner.set_mask&V52_PID_BIT(0x709)))||
       !delay_ms||delay_ms>6553500u)return false;
    DMXNetworkJournalStore::Record record{};
    if(store_.inspect(record)!=DMXJournalState::CLEAN)return false;
    attempted_=true;
    auto next=ops;
    if(!mutation_.init_durable(port,owner,store_.ops())||
       !mutation_.attach(next,delay_ms)||!mutation_.production_binding(next))return false;
    ops=next;ready_=true;return true;
  }
  DMXNetworkMutation *mutation(){return ready_?&mutation_:nullptr;}
 private:
  DMXNetworkJournalNvs nvs_;
  DMXNetworkJournalStore store_;
  DMXNetworkMutation mutation_;
  bool opened_{false},attempted_{false},ready_{false};
};
}  // namespace esphome::dmx
#endif
