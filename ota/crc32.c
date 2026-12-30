// SPDX-License-Identifier: BSD-3-Clause

#include "crc32.h"

uint32_t ota_crc32(uint32_t crc, const void *data, size_t size)
{
	static uint32_t table[256]; // in RAM, faster than from flash
	const uint8_t *byte = data;

	if (table[1] == 0) {
		for (uint32_t i = 256; i-- > 0; ) {
			uint32_t value = i;
			for (int bit = 0; bit < 8; bit++) {
				value = value & 1 ? value >> 1 ^ 0xEDB88320u : value >> 1;
			}
			table[i] = value;
		}
	}

	crc = ~crc;
	while (size-- > 0) {
		crc = table[(crc ^ *byte++) & 0xff] ^ crc >> 8;
	}
	return ~crc;
}
