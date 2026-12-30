// SPDX-License-Identifier: BSD-3-Clause

#ifndef OTA_CRC32_H
#define OTA_CRC32_H

#include <stddef.h>
#include <stdint.h>

// The usual CRC-32, the same as zlib's. Start with crc = 0, and pass the
// result back in to continue with more data.
uint32_t ota_crc32(uint32_t crc, const void *data, size_t size);

#endif // OTA_CRC32_H
