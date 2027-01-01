#pragma once
#ifdef ESP_DMX_V51_OWNER
#include <cstring>
#include "dmx_controller_owner.h"
namespace esphome::dmx {
// Static application binding, one outstanding transaction per entity, existing
// controller owner exclusively schedules wire actions. Caller owns lifecycle
// and periodic scheduling. No optimistic state or discovery-driven creation.
template<size_t RequestCapacity=4,size_t ResultCapacity=32>
class DMXStaticRdmEntity {
  static_assert(RequestCapacity>0&&RequestCapacity<=231&&ResultCapacity>0&&ResultCapacity<=231,
                "invalid static entity capacity");
 public:
  using Publish=void (*)(void *,const uint8_t *,size_t);
  using Status=void (*)(void *,v51_tx_state_t);
  DMXStaticRdmEntity()=default;
  DMXStaticRdmEntity(const DMXStaticRdmEntity&)=delete;
  DMXStaticRdmEntity& operator=(const DMXStaticRdmEntity&)=delete;
  bool bind(v51_owner_t *owner,const v51_tx_request_t &get,Publish publish,Status status,void *ctx,
            uint8_t immediate_get_retries=0){
    if(owner_||!owner||!publish||get.cc!=0x20||get.last_replay||get.pdl>sizeof(request_)||
       (get.pdl&&!get.pd)||get.result_capacity>sizeof(result_)||!get.result_capacity||
       (immediate_get_retries&&(get.allow_overflow||immediate_get_retries>=get.max_requests)))return false;
    owner_=owner;get_=get;publish_=publish;status_=status;ctx_=ctx;
    immediate_get_retries_=immediate_get_retries;
    if(get.pdl)std::memcpy(request_,get.pd,get.pdl);
    get_.pd=request_;get_.result=result_;
    return true;
  }
#ifdef ESP_DMX_V54_ROUTE
  using RoutedGet = bool (*)(void *, const v51_tx_request_t &, uint8_t, uint64_t &);
  using RetireGet = void (*)(void *);
  bool bind_route(void *ctx, RoutedGet submit, RetireGet retire) {
    if (id_ || writable_ || !submit || !retire || route_ || immediate_get_retries_)
      return false;
    route_ctx_ = ctx;
    route_ = submit;
    retire_ = retire;
    return true;
  }
#endif
  bool request(uint64_t now,uint64_t deadline,uint8_t flags=0){
    if(!owner_||id_)return false;
    get_.deadline_us=deadline;
#ifdef ESP_DMX_V54_ROUTE
    if (route_)
      return route_(route_ctx_, get_, flags, id_);
#endif
    if(!v51_owner_submit(owner_,&get_,flags,now,&id_))return false;
    if(!immediate_get_retries_||v51_tx_allow_get_retry(&owner_->tx,id_,immediate_get_retries_))return true;
    if(v51_tx_cancel(&owner_->tx,id_)&&v51_tx_release(&owner_->tx,id_,false))id_=0;
    return false;
  }
  // Optional explicit write binding. No broadcast, no separate queue. The
  // application supplies the PID-specific SET payload and scheduling budget.
  bool bind_write(const v51_tx_request_t &set){
    if(!owner_||id_||writable_||set.cc!=0x30||set.uid!=get_.uid||
       set.pid!=get_.pid||set.sd!=get_.sd||set.sd==0xffff||set.last_replay||
       set.allow_overflow)return false;
    set_=set;set_.pd=nullptr;set_.pdl=0;set_.result=result_;
    set_.result_capacity=sizeof(result_);writable_=true;return true;
  }
  bool write(const uint8_t *pd,size_t length,uint64_t now,uint64_t deadline,uint8_t flags=0){
    if(!writable_||id_||readback_required_||length>231||(length&&!pd))return false;
    set_.deadline_us=deadline;set_.pd=pd;set_.pdl=static_cast<uint8_t>(length);
    bool ok=v51_owner_submit(owner_,&set_,flags,now,&id_);
    set_.pd=nullptr;set_.pdl=0;
    writing_=ok;return ok;
  }
  bool pending()const{return id_!=0;}
  v51_tx_state_t state()const{
    const auto *s=id_?v51_tx_find(&owner_->tx,id_):nullptr;
    return s?s->state:V51_FREE;
  }
  bool readback_required()const{return readback_required_;}
  bool cancel(){return id_&&v51_tx_cancel(&owner_->tx,id_);}
  // A verifier is an application trust boundary, not a wire correlation
  // heuristic. It must prove the old operation cannot produce late responses.
  // Run only in the serialized owner context; no reentry, transport or mutation.
  struct Reconciliation {
    uint64_t id,uid,issued_us,deadline_us;
    uint16_t pid,sd;
    uint8_t cc,pdl;
    const uint8_t *pd;  // Immutable request bytes, valid only during the callback.
    v51_tx_state_t state;
    uint32_t sent;
    bool maybe_applied;
  };
  using VerifyReconciliation=bool (*)(void *,const Reconciliation &);
  uint64_t reconciliation_id()const{
    const auto *s=id_?v51_tx_find(&owner_->tx,id_):nullptr;
    return s&&s->state>=V51_OK&&s->quarantine?id_:0;
  }
  bool reconcile(uint64_t expected_id,VerifyReconciliation verify,void *ctx){
    if(!verify||!expected_id||expected_id!=reconciliation_id()||reconciling_)return false;
    const auto *s=v51_tx_find(&owner_->tx,id_);
    const Reconciliation proof{id_,s->request.uid,s->issued_us,s->request.deadline_us,
      s->request.pid,s->request.sd,s->request.cc,s->request.pdl,s->request_copy,
      s->state,s->sent,s->maybe_applied};
    reconciling_=true;
    const bool verified=verify(ctx,proof);
    reconciling_=false;
    if(!verified||expected_id!=reconciliation_id())return false;
    return collect_(true);
  }
  bool collect(){return collect_(false);}
 private:
  bool collect_(bool reconciled){
    if(reconciling_)return false;
    if(!id_)return false;
    const auto *s=v51_tx_find(&owner_->tx,id_);
    if(!s||s->state<V51_OK)return false;
    auto state=s->state;auto length=s->length;
    bool maybe_applied=s->maybe_applied;
    if(!v51_tx_release(&owner_->tx,id_,reconciled))return false;
    id_=0;
#ifdef ESP_DMX_V54_ROUTE
    if (retire_)
      retire_(route_ctx_);
#endif
    if(writing_){
      readback_required_=state==V51_OK||maybe_applied;
      writing_=false;
    }else if(state==V51_OK){
      readback_required_=false;
      publish_(ctx_,result_,length);
    }
    if(status_)status_(ctx_,state);
    return true;
  }
#ifdef ESP_DMX_V54_ROUTE
  void *route_ctx_{nullptr};
  RoutedGet route_{nullptr};
  RetireGet retire_{nullptr};
#endif
  v51_owner_t *owner_{nullptr};
  v51_tx_request_t get_{},set_{};
  Publish publish_{nullptr};
  Status status_{nullptr};
  void *ctx_{nullptr};
  uint64_t id_{0};
  bool writable_{false},writing_{false},readback_required_{false},reconciling_{false};
  uint8_t immediate_get_retries_{0};
  uint8_t request_[RequestCapacity]{},result_[ResultCapacity]{};
};
}
#endif
