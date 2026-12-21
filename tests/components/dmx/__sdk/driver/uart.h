#pragma once
using uart_port_t = int;
inline bool uart_is_driver_installed(uart_port_t) { return false; }
