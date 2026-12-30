// SPDX-License-Identifier: BSD-3-Clause
// Flash layout, as offsets from the start of the flash. ota.cmake reads the
// numbers from here too: keep them plain hex.
//
//   bootloader | state | slot A | slot B | Bluetooth pairing (btstack)
//
// The bootloader cannot be updated over the air, so none of this may change
// for a car that is updated that way.

#ifndef OTA_LAYOUT_H
#define OTA_LAYOUT_H

#define OTA_STATE_OFFSET   0x008000
#define OTA_SLOT_A_OFFSET  0x00A000
#define OTA_SLOT_B_OFFSET  0x104000
#define OTA_SLOT_SIZE      0x0FA000

#define OTA_SECTOR_SIZE 4096u
#define OTA_PAGE_SIZE   256u
#define OTA_SLOT_COUNT  2u

static inline unsigned int ota_slot_offset(unsigned int slot)
{
	return slot == 0 ? OTA_SLOT_A_OFFSET : OTA_SLOT_B_OFFSET;
}

#endif // OTA_LAYOUT_H
