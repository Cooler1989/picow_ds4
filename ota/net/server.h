// SPDX-License-Identifier: BSD-3-Clause
// The web server for updates, on lwIP's raw API

#ifndef OTA_SERVER_H
#define OTA_SERVER_H

#include <stdbool.h>
#include <stdint.h>

#include "http.h"

// Call with lwIP locked. info must stay valid.
bool ota_server_start(const struct ota_http_info *info);

// True when it is time to restart: after an update, or when asked to
bool ota_server_wants_restart(void);

// Time since somebody last used it, or since the start
uint32_t ota_server_idle_ms(void);

#endif // OTA_SERVER_H
