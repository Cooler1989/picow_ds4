// SPDX-License-Identifier: BSD-3-Clause

#ifndef OTA_FLASH_CORES_H
#define OTA_FLASH_CORES_H

// Call when the other core is running. From then on it is paused while the
// flash is written, for which it must have called flash_safe_execute_core_init().
void ota_flash_other_core_runs(void);

#endif // OTA_FLASH_CORES_H
