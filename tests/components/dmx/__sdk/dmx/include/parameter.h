#pragma once
#include "rdm/responder/include/utils.h"
// Declarations only. Definitions come from the production ESP-DMX object.
extern "C" {
rdm_pid_t dmx_parameter_commit(dmx_port_t);
}
