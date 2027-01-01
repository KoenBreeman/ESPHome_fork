#pragma once
#if defined(ESP_DMX_V52_NETWORK_SET) && defined(USE_ESP32)
#include <nvs.h>
#include "dmx_network_journal_store.h"

namespace esphome::dmx {
// Existing ESP-IDF NVS, product-owned handle and unique key (<=15 chars).
// Does not initialize/erase NVS, store network settings, or own the handle.
// The owner maintains handle lifetime, serialized access and key uniqueness.
class DMXNetworkJournalNvs {
 public:
  DMXNetworkJournalNvs()=default;
  DMXNetworkJournalNvs(const DMXNetworkJournalNvs&)=delete;
  DMXNetworkJournalNvs& operator=(const DMXNetworkJournalNvs&)=delete;
  bool init(nvs_handle_t handle,const char *key){
    if(ready_||!handle||!key)return false;
    size_t n=std::strlen(key);
    if(!n||n>15)return false;
    handle_=handle;std::memcpy(key_,key,n+1);ready_=true;return true;
  }
  DMXNetworkJournalStore::Storage storage(){return {this,read_,write_};}
 private:
  static DMXNetworkJournalStore::Read read_(void *ctx,uint8_t *out,size_t n){
    auto &s=*static_cast<DMXNetworkJournalNvs*>(ctx);
    using Read=DMXNetworkJournalStore::Read;
    if(!s.ready_||!out)return Read::ERROR;
    size_t actual=n;
    auto err=nvs_get_blob(s.handle_,s.key_,out,&actual);
    if(err==ESP_ERR_NVS_NOT_FOUND)return Read::MISSING;
    return err==ESP_OK&&actual==n?Read::OK:Read::ERROR;
  }
  static bool write_(void *ctx,const uint8_t *data,size_t n){
    auto &s=*static_cast<DMXNetworkJournalNvs*>(ctx);
    return s.ready_&&data&&nvs_set_blob(s.handle_,s.key_,data,n)==ESP_OK&&
      nvs_commit(s.handle_)==ESP_OK;
  }
  nvs_handle_t handle_{};
  char key_[16]{};
  bool ready_{false};
};
}  // namespace esphome::dmx
#endif
