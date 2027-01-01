#pragma once
#include "rdm/responder/include/utils.h"
// Declarations only. Definitions come from the production ESP-DMX object.
extern "C" {
bool rdm_v51_register_uart_comms(dmx_port_t);
bool rdm_v51_register_unit_number(dmx_port_t, rdm_sub_device_t, uint32_t);
}
