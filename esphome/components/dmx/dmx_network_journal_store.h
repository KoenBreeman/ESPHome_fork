#pragma once
#ifdef ESP_DMX_V52_NETWORK_SET
#include <cstring>
#include "dmx_network_journal.h"

namespace esphome::dmx {
// One versioned journal record, NOT a second network-settings store.
// Storage is owned by the existing product owner. All calls are serialized
// in its application task; no ISR, RDM callback, or automatic boot recovery.
class DMXNetworkJournalStore {
 public:
  static constexpr size_t SIZE=265;
  enum class Read { OK, MISSING, ERROR };
  enum class Phase : uint8_t { CLEAN, INTENT, OUTCOME };
  struct Record {
    uint32_t owner{0};
    uint64_t generation{0},token{0};
    uint16_t pid{0};
    uint8_t length{0};
    Phase phase{Phase::CLEAN};
    v52_owner_result_t result{V52_OWNER_OK};
    uint8_t pd[231]{};
  };
  struct Storage {
    void *ctx;
    Read (*read)(void *,uint8_t *,size_t);
    bool (*write_commit)(void *,const uint8_t *,size_t);
  };
  using RecoveryProof=bool (*)(void *,const Record &);
  DMXNetworkJournalStore()=default;
  DMXNetworkJournalStore(const DMXNetworkJournalStore&)=delete;
  DMXNetworkJournalStore& operator=(const DMXNetworkJournalStore&)=delete;

  bool init(uint32_t owner,const Storage &storage){
    if(configured_||!owner||!storage.read||!storage.write_commit)return false;
    owner_=owner;storage_=storage;configured_=true;return true;
  }
  // Factory commissioning only; missing is never implicitly clean. Caller
  // authenticates local operator and establishes a safe physical baseline.
  bool provision(bool locally_authorized){
    if(!configured_||latched_||admitted_||!locally_authorized)return false;
    uint8_t bytes[SIZE]{};
    if(storage_.read(storage_.ctx,bytes,SIZE)!=Read::MISSING)return false;
    Record clean{};clean.owner=owner_;return persist_(clean);
  }
  DMXJournalState inspect(Record &out){
    if(!configured_||latched_)return DMXJournalState::UNKNOWN;
    uint8_t bytes[SIZE]{};
    if(storage_.read(storage_.ctx,bytes,SIZE)!=Read::OK||
       !decode_(bytes,out)||out.owner!=owner_)return DMXJournalState::UNKNOWN;
    return out.phase==Phase::CLEAN?DMXJournalState::CLEAN:DMXJournalState::RECOVERY_REQUIRED;
  }
  // Before registration and on a fresh instance ONLY. Proof verifies actual
  // AND staged owner settings; no replay of wire token or mutation.
  bool recover(uint64_t generation,uint64_t token,RecoveryProof proof,void *ctx){
    Record r{};
    if(admitted_||!proof||!generation||!token||
       inspect(r)!=DMXJournalState::RECOVERY_REQUIRED||
       r.generation!=generation||r.token!=token||!proof(ctx,r))return false;
    Record observed{};
    if(inspect(observed)!=DMXJournalState::RECOVERY_REQUIRED||
       !equal_(r,observed))return false;
    return clean_(r);
  }
  DMXNetworkJournalOps ops(){
    return {this,load_,begin_,finish_,clear_};
  }
 private:
  static void put_(uint8_t *p,uint64_t value,size_t n){
    for(size_t i=0;i<n;++i){p[n-1-i]=static_cast<uint8_t>(value);value>>=8;}
  }
  static uint64_t get_(const uint8_t *p,size_t n){
    uint64_t v=0;for(size_t i=0;i<n;++i)v=(v<<8)|p[i];return v;
  }
  static uint32_t crc_(const uint8_t *p,size_t n){
    uint32_t c=0xffffffffu;
    for(size_t i=0;i<n;++i){c^=p[i];for(unsigned b=0;b<8;++b)c=(c>>1)^((c&1)?0xedb88320u:0);}
    return c^0xffffffffu;
  }
  static void encode_(const Record &r,uint8_t *b){
    std::memset(b,0,SIZE);
    std::memcpy(b,"DMXJ",4);b[4]=1;b[5]=static_cast<uint8_t>(r.phase);
    b[6]=static_cast<uint8_t>(r.result);b[7]=r.length;
    put_(b+8,r.owner,4);put_(b+12,r.generation,8);put_(b+20,r.token,8);
    put_(b+28,r.pid,2);std::memcpy(b+30,r.pd,r.length);
    put_(b+261,crc_(b,261),4);
  }
  static bool decode_(const uint8_t *b,Record &out){
    if(std::memcmp(b,"DMXJ",4)||b[4]!=1||b[5]>2||b[6]>V52_OWNER_AMBIGUOUS||
       b[7]>231||get_(b+261,4)!=crc_(b,261))return false;
    Record r{};r.phase=static_cast<Phase>(b[5]);r.result=static_cast<v52_owner_result_t>(b[6]);
    r.length=b[7];r.owner=static_cast<uint32_t>(get_(b+8,4));r.generation=get_(b+12,8);
    r.token=get_(b+20,8);r.pid=static_cast<uint16_t>(get_(b+28,2));
    std::memcpy(r.pd,b+30,r.length);
    for(size_t i=30+r.length;i<261;++i)if(b[i])return false;
    if(!r.owner)return false;
    if(r.phase==Phase::CLEAN){
      if(r.token||r.pid||r.length||r.result!=V52_OWNER_OK)return false;
    }else if(!r.generation||!r.token||
       v52_ipv4_check(r.pid,0x30,0,V52_REQUEST,r.pd,r.length)!=V52_OK||
       (r.phase==Phase::INTENT&&r.result!=V52_OWNER_OK))return false;
    out=r;return true;
  }
  static bool equal_(const Record &a,const Record &b){
    uint8_t x[SIZE],y[SIZE];encode_(a,x);encode_(b,y);return !std::memcmp(x,y,SIZE);
  }
  bool persist_(const Record &r){
    uint8_t bytes[SIZE],check[SIZE];encode_(r,bytes);
    if(!storage_.write_commit(storage_.ctx,bytes,SIZE)||
       storage_.read(storage_.ctx,check,SIZE)!=Read::OK||std::memcmp(bytes,check,SIZE)){
      latched_=true;return false;
    }
    return true;
  }
  bool clean_(const Record &r){
    Record clean{};clean.owner=owner_;clean.generation=r.generation;return persist_(clean);
  }
  static DMXJournalState load_(void *ctx){
    auto &s=*static_cast<DMXNetworkJournalStore*>(ctx);Record r{};
    if(s.admitted_)return DMXJournalState::UNKNOWN;
    auto state=s.inspect(r);
    if(state==DMXJournalState::CLEAN)s.admitted_=true;
    return state;
  }
  static bool begin_(void *ctx,uint64_t token,uint16_t pid,const uint8_t *pd,size_t n){
    auto &s=*static_cast<DMXNetworkJournalStore*>(ctx);Record r{};
    if(!s.admitted_||!token||s.inspect(r)!=DMXJournalState::CLEAN||
       r.generation==UINT64_MAX||v52_ipv4_check(pid,0x30,0,V52_REQUEST,pd,n)!=V52_OK)return false;
    ++r.generation;r.token=token;r.pid=pid;r.length=static_cast<uint8_t>(n);
    r.phase=Phase::INTENT;if(n)std::memcpy(r.pd,pd,n);return s.persist_(r);
  }
  static bool finish_(void *ctx,uint64_t token,v52_owner_result_t result){
    auto &s=*static_cast<DMXNetworkJournalStore*>(ctx);Record r{};
    if(!s.admitted_||s.inspect(r)!=DMXJournalState::RECOVERY_REQUIRED||
       r.phase!=Phase::INTENT||r.token!=token||
       static_cast<unsigned>(result)>V52_OWNER_AMBIGUOUS)return false;
    r.phase=Phase::OUTCOME;r.result=result;return s.persist_(r);
  }
  static bool clear_(void *ctx,uint64_t token){
    auto &s=*static_cast<DMXNetworkJournalStore*>(ctx);Record r{};
    if(!s.admitted_||s.inspect(r)!=DMXJournalState::RECOVERY_REQUIRED||
       r.phase!=Phase::OUTCOME||r.token!=token||r.result==V52_OWNER_AMBIGUOUS)return false;
    return s.clean_(r);
  }
  Storage storage_{};
  uint32_t owner_{0};
  bool configured_{false},admitted_{false},latched_{false};
};
}  // namespace esphome::dmx
#endif
