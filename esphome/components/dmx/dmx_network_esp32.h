#pragma once
#if defined(ESP_DMX_V52_NETWORK) && defined(USE_ESP32)
#include <esp_netif.h>
#include "dmx_network_snapshot.h"

namespace esphome::dmx {
// Invoke from existing network-owner application task, never from RDM.
// Supply the actual Wifi get_esp_netif_sta() or Ethernet get_esp_netif()
// handle. Identity/type/label are explicit product data. No guessed
// DHCP/route/persistence facts and no new networking component.
inline bool dmx_network_read_link(esp_netif_t *netif,uint32_t id,uint16_t type,
                                  v52_text_t label,v52_interface_t &out) {
  if(!netif||!id||id>0xffffff00u||label.length>32||
      (label.length&&!label.bytes))return false;
  v52_interface_t result{};
  result.id=id;result.type=type;result.label=label;
  result.get_mask=V52_PID_BIT(0x701);
  if(esp_netif_get_mac(netif,result.hardware)==ESP_OK)
    result.get_mask|=V52_PID_BIT(0x702);
  out=result;
  return true;
}
inline uint32_t dmx_network_host_ipv4(uint32_t network_order){
  uint8_t b[4];std::memcpy(b,&network_order,sizeof(b));
  return uint32_t(b[0])<<24|uint32_t(b[1])<<16|uint32_t(b[2])<<8|b[3];
}
inline bool dmx_network_prefix(uint32_t mask,uint8_t &prefix){
  uint8_t n=0;
  while(mask&0x80000000u){++n;mask<<=1;}
  if(mask)return false;
  prefix=n;return true;
}
// Copy configured owner settings separately from the active lease.
inline bool dmx_network_manual_ipv4(uint32_t address, uint32_t mask, v52_interface_t &out) {
  uint8_t prefix;
  if (!address || !dmx_network_prefix(mask, prefix))
    return false;
  out.configured = address;
  out.configured_prefix = prefix;
  out.get_mask |= V52_PID_BIT(0x706);
  return true;
}

// DHCP mode/status are protocol facts from the actual application owner;
// do not cast the IDF enum to RDM. Refresh these with the same owner epoch.
// Caller can omit the PID if it cannot establish that mapping.
inline bool dmx_network_read_current(esp_netif_t *netif,bool dhcp,uint8_t status,
                                     v52_interface_t &out){
  esp_netif_ip_info_t info{};
  uint8_t prefix;
  if(!netif||status>2||esp_netif_get_ip_info(netif,&info)!=ESP_OK||
     !dmx_network_prefix(dmx_network_host_ipv4(info.netmask.addr),prefix))return false;
  out.dhcp=dhcp;out.dhcp_status=status;
  out.current=dmx_network_host_ipv4(info.ip.addr);out.current_prefix=prefix;
  out.get_mask|=V52_PID_BIT(0x703)|V52_PID_BIT(0x705);
  return true;
}
// Compare the active owner interface after APPLY or restoration. This proof
// covers the live address only. The journal also requires durable owner proof.
inline bool dmx_confirm_current(esp_netif_t *netif, uint32_t address, uint8_t prefix) {
  v52_interface_t live{};
  return prefix <= 32 && dmx_network_read_current(netif, false, 2, live) &&
         live.current == address && live.current_prefix == prefix;
}

// Actual resolver handle selected by ESPHome's network owner, not inferred
// from arbitrary WiFi/Ethernet presence. Explicit DNS indexes; no fallback.
inline bool dmx_network_read_dns(esp_netif_t *netif,uint8_t index,v52_snapshot_t &out){
  if(!netif||index>2)return false;
  const esp_netif_dns_type_t types[]={ESP_NETIF_DNS_MAIN,ESP_NETIF_DNS_BACKUP,ESP_NETIF_DNS_FALLBACK};
  esp_netif_dns_info_t dns{};
  if(esp_netif_get_dns_info(netif,types[index],&dns)!=ESP_OK||dns.ip.type!=ESP_IPADDR_TYPE_V4)return false;
  out.dns[index]=dmx_network_host_ipv4(dns.ip.u_addr.ip4.addr);
  out.dns_available|=uint8_t(1u<<index);out.get_mask|=V52_PID_BIT(0x70b);
  return true;
}


// Explicit single-interface product. Pass the configured ESPHome WiFi or
// Ethernet component from its application task after network setup.
template<typename Component> esp_netif_t *dmx_owner_netif(Component &component) {
  if constexpr (requires { component.get_esp_netif_sta(); }) {
    return component.get_esp_netif_sta();
  } else {
    return component.get_esp_netif();
  }
}

template<size_t N, typename Component>
bool dmx_publish_link(DMXNetworkSnapshot<N> &cache, Component &component, uint32_t id,
                      uint16_t type, v52_text_t label, bool dhcp, uint8_t status) {
  esp_netif_t *netif = dmx_owner_netif(component);
  v52_interface_t link{};
  if (!component.is_connected() || !dmx_network_read_link(netif, id, type, label, link) ||
      !dmx_network_read_current(netif, dhcp, status, link) ||
      !component.is_connected() || dmx_owner_netif(component) != netif ||
      !dmx_confirm_current(netif, link.current, link.current_prefix)) {
    cache.invalidate();
    return false;
  }
  v52_snapshot_t snapshot{};
  snapshot.interfaces = &link;
  snapshot.count = 1;
  snapshot.get_mask = 1u | link.get_mask;
  if (cache.publish(snapshot))
    return true;
  cache.invalidate();
  return false;
}

}
#endif
