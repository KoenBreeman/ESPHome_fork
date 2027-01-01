#pragma once
#ifdef ESP_DMX_V52_NETWORK
#include <atomic>
#include <cstring>
#include "rdm/v52/native_network.h"

namespace esphome::dmx {
template<size_t N> class DMXNetworkSnapshot {
  static_assert(N>0&&N<=V52_MAX_INTERFACES,"invalid interface capacity");
 public:
  DMXNetworkSnapshot()=default;
  DMXNetworkSnapshot(const DMXNetworkSnapshot&)=delete;
  DMXNetworkSnapshot& operator=(const DMXNetworkSnapshot&)=delete;
  // Sole network-owner task supplies current facts. No stack calls inside
  // this cache. Failure leaves prior snapshot unchanged.
  bool publish(const v52_snapshot_t &s) {
    if(s.count>N||(s.count&&!s.interfaces)||(s.get_mask&~V52_GET_MASK)||
       !(s.get_mask&1u)||s.hostname.length>63||s.domain.length>231||
       (s.hostname.length&&!s.hostname.bytes)||(s.domain.length&&!s.domain.bytes))return false;
    for(size_t i=0;i<s.count;i++){
      const auto &p=s.interfaces[i];
      if(!p.id||p.id>0xffffff00u||p.label.length>32||
         (p.label.length&&!p.label.bytes)||(p.get_mask&~s.get_mask))return false;
      for(size_t j=0;j<i;j++)if(p.id==s.interfaces[j].id)return false;
    }
    if(this->busy_.test_and_set(std::memory_order_acquire))return false;
    this->snap_=s;
    this->snap_.interfaces=this->interfaces_;
    for(size_t i=0;i<s.count;i++){
      this->interfaces_[i]=s.interfaces[i];
      copy(this->labels_[i],s.interfaces[i].label,this->interfaces_[i].label);
    }
    copy(this->hostname_,s.hostname,this->snap_.hostname);
    copy(this->domain_,s.domain,this->snap_.domain);
    this->ready_.store(true,std::memory_order_release);
    this->busy_.clear(std::memory_order_release);
    return true;
  }
  // On owner disconnect/reset, call until successful before reusing handles.
  // Does not revoke an already acquired immutable snapshot.
  bool invalidate(){
    // Revoke future acquisitions immediately, even while a reader holds a lease.
    // The acquired bytes remain immutable until that reader releases.
    this->ready_.store(false,std::memory_order_release);
    if(this->busy_.test_and_set(std::memory_order_acquire))return false;
    this->busy_.clear(std::memory_order_release);
    return true;
  }
  v52_network_ops_t ops(uint16_t mask) {
    v52_network_ops_t result{};
    result.ctx=this;result.acquire=acquire_;result.release=release_;result.get_mask=mask;
    return result;
  }
 private:
  static void copy(uint8_t *dst,v52_text_t src,v52_text_t &out){
    if(src.length)std::memmove(dst,src.bytes,src.length);
    out={dst,src.length};
  }
  static bool acquire_(void *ctx,v52_snapshot_t *out){
    auto *self=static_cast<DMXNetworkSnapshot*>(ctx);
    if(self->busy_.test_and_set(std::memory_order_acquire))return false;
    if(!self->ready_.load(std::memory_order_acquire)){self->busy_.clear(std::memory_order_release);return false;}
    *out=self->snap_;return true;
  }
  static void release_(void *ctx){
    static_cast<DMXNetworkSnapshot*>(ctx)->busy_.clear(std::memory_order_release);
  }
  std::atomic_flag busy_=ATOMIC_FLAG_INIT;
  std::atomic<bool> ready_{false};
  v52_snapshot_t snap_{};
  v52_interface_t interfaces_[N]{};
  uint8_t labels_[N][32]{},hostname_[63]{},domain_[231]{};
};
}
#endif
