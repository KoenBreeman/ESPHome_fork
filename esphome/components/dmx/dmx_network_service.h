#pragma once
#if defined(USE_DMX_RDM_NETWORK) && !defined(ESP_DMX_V52_NETWORK)
#error "rdm_network requires separately enabled ESP_DMX_V52_NETWORK"
#endif
#ifdef USE_DMX_RDM_NETWORK
#include "dmx_network_esp32.h"
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif
#ifdef USE_ETHERNET
#include "esphome/components/ethernet/ethernet_component.h"
#endif
#ifdef ESP_DMX_V52_NETWORK_SET
#include "dmx_network_mutation.h"
#endif
#include <string>

namespace esphome::dmx {
class DMXNetworkService
#ifdef USE_DMX_WIFI_IP_EVENTS
    : public wifi::WiFiIPStateListener
#ifdef USE_DMX_ETH_IP_EVENTS
    , public ethernet::EthernetIPStateListener
#endif
#elif defined(USE_DMX_ETH_IP_EVENTS)
    : public ethernet::EthernetIPStateListener
#endif
{

 public:
  static constexpr uint16_t MASK=V52_PID_BIT(0x700)|V52_PID_BIT(0x701)|
      V52_PID_BIT(0x702)|V52_PID_BIT(0x705);
  uint16_t supported_mask() const {
#if defined(USE_WIFI) && defined(USE_WIFI_MANUAL_IP)
    if (!ethernet_)
      return MASK | V52_PID_BIT(0x706);
#endif
    return MASK;
  }

  uint8_t parameter_count() const { return supported_mask() == MASK ? 4 : 5; }
  void configure(bool ethernet,uint32_t id,uint16_t type,const std::string &name,uint32_t period){
    ethernet_=ethernet;id_=id;type_=type;label_=name;period_=period;
  }
  uint32_t period()const{return period_;}
  bool requested()const{return id_!=0;}
  bool install(dmx_port_t port, void (*schedule_refresh)(void *), void *context){
    auto ops=cache_.ops(supported_mask());
#ifdef ESP_DMX_V52_NETWORK_SET
    // A product-specific owner must supply its complete GET mask too.
    // Generic YAML deliberately remains read-only.
#endif
    if (!requested() || installed_ || closed_ || !schedule_refresh)
      return false;
#ifdef USE_DMX_WIFI_IP_EVENTS
    if (!ethernet_ && !wifi::global_wifi_component)
      return false;
#endif
#ifdef USE_DMX_ETH_IP_EVENTS
    if (ethernet_ && !ethernet::global_eth_component)
      return false;
#endif
    if (!rdm_v52_register_network(port, &ops))
      return false;
    schedule_refresh_ = schedule_refresh;
    context_ = context;
    installed_ = true;
#ifdef USE_DMX_WIFI_IP_EVENTS
    if (!ethernet_)
      wifi::global_wifi_component->add_ip_state_listener(this);
#endif
#ifdef USE_DMX_ETH_IP_EVENTS
    if (ethernet_)
      ethernet::global_eth_component->add_ip_state_listener(this);
#endif
    // The owner may already be connected before registration.
    refresh();
    return true;
  }
  // The network listener is setup-lifetime; late events cannot republish.
  void close() {
    if (installed_ && !closed_) {
      closed_ = true;
      cache_.invalidate();
    }
  }
#if defined(USE_DMX_WIFI_IP_EVENTS) || defined(USE_DMX_ETH_IP_EVENTS)
  void on_ip_state(const network::IPAddresses &, const network::IPAddress &,
                   const network::IPAddress &) override {
    // IP listeners may run before the owner updates its connection state.
    if (!installed_ || closed_)
      return;
    cache_.invalidate();
    schedule_refresh_(context_);
  }
#endif
  void refresh(){
    if (!installed_ || closed_)
      return;
    auto current_owner = [this](bool &connected) -> esp_netif_t * {
      esp_netif_t *netif=nullptr;
      connected=false;
#ifdef USE_WIFI
    if(!ethernet_&&wifi::global_wifi_component){
      netif=wifi::global_wifi_component->get_esp_netif_sta();
      connected=wifi::global_wifi_component->is_connected();
    }
#endif
#ifdef USE_ETHERNET
    if(ethernet_&&ethernet::global_eth_component){
      netif=ethernet::global_eth_component->get_esp_netif();
      connected=ethernet::global_eth_component->is_connected();
    }
#endif
      return netif;
    };
    bool connected = false;
    esp_netif_t *netif = current_owner(connected);
    v52_interface_t iface{};
    if(!dmx_network_read_link(netif,id_,type_,
         {reinterpret_cast<const uint8_t*>(label_.data()),label_.size()},iface)){
      cache_.invalidate();return;
    }
    // Table A-3 DHCP_STATUS_UNKNOWN is used when lease origin is not known.
    // Do NOT infer configured DHCP mode from live netif/client status.
    if (connected) {
      if (!dmx_network_read_current(netif, false, 2, iface) ||
          !dmx_confirm_current(netif, iface.current, iface.current_prefix)) {
        cache_.invalidate();
        return;
      }
      iface.get_mask &= ~V52_PID_BIT(0x703);
      if (!iface.current)
        iface.get_mask &= ~V52_PID_BIT(0x705);
    }
#if defined(USE_WIFI) && defined(USE_WIFI_MANUAL_IP)
    if (connected && !ethernet_ && wifi::global_wifi_component) {
      // The STA owner resolves the selected profile from its existing table.
      // An absent manual entry never falls back to the current DHCP address.
      const auto manual = wifi::global_wifi_component->get_sta().get_manual_ip();
      if (manual && manual->static_ip.is_ip4() && manual->subnet.is_ip4()) {
        const esp_ip4_addr_t ip = manual->static_ip;
        const esp_ip4_addr_t mask = manual->subnet;
        if (!dmx_network_manual_ipv4(dmx_network_host_ipv4(ip.addr), dmx_network_host_ipv4(mask.addr), iface)) {
          cache_.invalidate();
          return;
        }
      }
    }
#endif
    // A disconnect or owner replacement invalidates the sampled address,
    // even when the previous netif still returns its cached lease.
    bool still_connected = false;
    if (current_owner(still_connected) != netif || connected != still_connected) {
      cache_.invalidate();
      return;
    }
    v52_snapshot_t snap{};snap.interfaces=&iface;snap.count=1;snap.get_mask=supported_mask();
    // A missed publication must not expose stale facts after the old lease ends.
    if(!cache_.publish(snap))cache_.invalidate();
  }
 private:
  DMXNetworkSnapshot<1> cache_;
  std::string label_;
  uint32_t id_{0},period_{1000};
  uint16_t type_{0};
  void (*schedule_refresh_)(void *){nullptr};
  void *context_{nullptr};
  bool ethernet_{false};
  bool installed_{false};
  bool closed_{false};
};
}
#endif
