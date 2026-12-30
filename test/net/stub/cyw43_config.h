// SPDX-License-Identifier: BSD-3-Clause
// The DHCP server only needs the time from the Wi-Fi driver
#include "lwip/sys.h"
#define cyw43_hal_ticks_ms sys_now
