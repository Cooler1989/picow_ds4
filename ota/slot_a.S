// Slot A's program file is also the one to flash by cable, so it contains the
// bootloader too
.section .ota_bootloader, "a"
.incbin OTA_BOOTLOADER_BIN

.section .ota_header, "a"
.fill 256, 1, 0xff
