#pragma once
#ifdef ESP_DMX_V52_NETWORK_SET
#include <atomic>
#include <cstring>
#include "dmx_network_journal.h"
#include "rdm/v52/native_network.h"
#include "rdm/v52/rdm_v52_apply.h"
#include "rdm/responder/include/queue_status.h"

namespace esphome::dmx {
class DMXNetworkMutation {
 public:
  DMXNetworkMutation()=default;
  DMXNetworkMutation(const DMXNetworkMutation&)=delete;
  DMXNetworkMutation& operator=(const DMXNetworkMutation&)=delete;
  bool init(dmx_port_t port,const v52_apply_ops_t &owner){
    if(initialized_||!v52_apply_init(&job_,&owner))return false;
    port_=port;initialized_=true;return true;
  }
  // Production owner path: require a clean durable recovery state before
  // registering any SET capability. The original init remains a bench fixture.
  bool init_durable(dmx_port_t port,const v52_apply_ops_t &owner,const DMXNetworkJournalOps &journal){
    if(initialized_||!v52_apply_init(&job_,&owner)||!journal_.init(journal))return false;
    durable_=true;port_=port;initialized_=true;return true;
  }
  bool attach(v52_network_ops_t &ops,uint32_t delay_ms){
    if(!initialized_||!delay_ms||delay_ms>6553500u||ops.set_mask)return false;
    ops.set_ctx=this;ops.set_mask=job_.ops.set_mask;ops.delay_ms=delay_ms;
    ops.reserve=reserve_;ops.arm=arm_;ops.abort=abort_;return true;
  }
  // Sole RDM task calls once after each rdm_send_response(), including failure.
  void confirm_dispatch(){
    if(state_.load(std::memory_order_acquire)!=ARMED)return;
    if(rdm_response_pending(port_,token_))state_.store(READY,std::memory_order_release);
    else state_.store(EMPTY,std::memory_order_release);
  }
  // Sole application/owner task. Configuration callbacks run outside driver
  // lock; actual product owner must serialize shutdown/disable with service.
  // Never run this in the RDM task or ISR. False gate rejects, not retries.
  bool service(bool execution_gate) {
    return service([execution_gate]() { return execution_gate; });
  }

  // The application evaluates its current authorization on both sides of
  // durable admission. A revoked grant cannot reach the mutation callbacks.
  template<class Gate> bool service(Gate execution_allowed) {
    unsigned expected=READY;
    if(state_.compare_exchange_strong(expected,RUNNING,std::memory_order_acq_rel)){
      if(!rdm_response_pending(port_,token_)){
        state_.store(EMPTY,std::memory_order_release);return false;
      }
      if(!v52_apply_submit(&job_,token_,pid_,0,pd_,length_,false)){
        state_.store(FAULT,std::memory_order_release);return false;
      }
      journal_active_=false;
      journal_failed_=false;
      auto authorized = [&]() { return !closed_.load(std::memory_order_acquire) && execution_allowed(); };
      const bool execution_gate = authorized();
      if(execution_gate&&durable_){
        journal_active_=journal_.begin(token_,pid_,pd_,length_);
        journal_failed_=!journal_active_;
      }
      // Durable storage may have taken time. Revalidate the exact queue
      // token immediately before admitting the existing network owner.
      // If revoked, retain the journal outcome for explicit recovery.
      auto live = [&]() { return authorized() && rdm_response_pending(port_,token_); };
      if(execution_gate&&!journal_failed_&&live())
        v52_apply_run_guarded(&job_, [](void *ctx) { return (*static_cast<decltype(live) *>(ctx))(); }, &live);
      else v52_apply_cancel(&job_);
      if(journal_active_){
        uint64_t token;v52_owner_result_t result;
        if(!v52_apply_result(&job_,&token,&result)||!journal_.finish(token,result))
          journal_failed_=true;
      }
      state_.store(TERMINAL,std::memory_order_release);
    }
    if(state_.load(std::memory_order_acquire)!=TERMINAL)return false;
    uint64_t token;v52_owner_result_t result;
    if(!v52_apply_result(&job_,&token,&result)){
      state_.store(FAULT,std::memory_order_release);return false;
    }
    // A vanished token after execution must never silently permit another SET.
    if(!rdm_response_pending(port_,token)){
      state_.store(FAULT,std::memory_order_release);return false;
    }
    const uint8_t nack[]={0,static_cast<uint8_t>(RDM_NR_HARDWARE_FAULT)};
    bool ok=result==V52_OWNER_OK&&!journal_failed_?
      rdm_complete_response(port_,token,RDM_RESPONSE_TYPE_ACK,nullptr,0):
      rdm_complete_response(port_,token,RDM_RESPONSE_TYPE_NACK_REASON,nack,2);
    if(!ok)return false; // retry publication only, never repeat mutation
    if(!v52_apply_release(&job_,token,true)){
      state_.store(FAULT,std::memory_order_release);return false;
    }
    bool fault=result==V52_OWNER_AMBIGUOUS||journal_failed_;
    // Never clear pending/ambiguous evidence; publication cannot be repeated.
    if(journal_active_&&!fault&&!journal_.clear(token))fault=true;
    state_.store(fault?FAULT:EMPTY,std::memory_order_release);
    return true;
  }
  // Application shutdown; a concurrent responder may finish arming but it
  // cannot authorize owner execution. No journal I/O for a cancelled READY job.
  void close() {
    closed_.store(true, std::memory_order_release);
    service(false);
  }
  bool owns(dmx_port_t port)const{return initialized_&&port_==port;}
  // Bench init() cannot be attached to a production hub.
  bool production_binding(const v52_network_ops_t &ops)const{
    return initialized_&&durable_&&!closed_.load(std::memory_order_acquire)&&idle()&&ops.set_ctx==this&&
      ops.set_mask==job_.ops.set_mask&&ops.reserve==reserve_&&
      ops.arm==arm_&&ops.abort==abort_&&ops.delay_ms&&ops.delay_ms<=6553500u;
  }

  bool faulted()const{return state_.load(std::memory_order_acquire)==FAULT;}
  bool idle()const{return state_.load(std::memory_order_acquire)==EMPTY;}
 private:
  enum : unsigned {EMPTY,RESERVED,ARMED,READY,RUNNING,TERMINAL,FAULT};
  static bool reserve_(void *ctx,uint16_t pid,const uint8_t *pd,size_t n){
    auto *s=static_cast<DMXNetworkMutation*>(ctx);
    if(s->closed_.load(std::memory_order_acquire)||n>sizeof(s->pd_)||(n&&!pd))return false;
    unsigned expected=EMPTY;
    if(!s->state_.compare_exchange_strong(expected,RESERVED,std::memory_order_acq_rel))return false;
    s->pid_=pid;s->length_=n;if(n)std::memcpy(s->pd_,pd,n);return true;
  }
  static void arm_(void *ctx,uint64_t token){
    auto *s=static_cast<DMXNetworkMutation*>(ctx);s->token_=token;
    s->state_.store(ARMED,std::memory_order_release);
  }
  static void abort_(void *ctx){static_cast<DMXNetworkMutation*>(ctx)->state_.store(EMPTY,std::memory_order_release);}
  std::atomic<unsigned> state_{EMPTY};
  std::atomic<bool> closed_{false};
  bool initialized_{false};
  bool durable_{false},journal_active_{false},journal_failed_{false};
  DMXNetworkJournal journal_;
  dmx_port_t port_{};
  uint64_t token_{0};
  uint16_t pid_{0};
  size_t length_{0};
  uint8_t pd_[231]{};
  v52_apply_job_t job_{};
};
}
#endif
