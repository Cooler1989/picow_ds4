add_executable(ota_bootloader
	main.c
	../crc32.c
	../image.c
	../select.c
	../state.c
	../pico/flash.c
)
target_compile_definitions(ota_bootloader PRIVATE OTA_BOOTLOADER=1)
if (OTA_TRIAL_WATCHDOG_MS) # for the emulator tests
	target_compile_definitions(ota_bootloader PRIVATE OTA_TRIAL_WATCHDOG_MS=${OTA_TRIAL_WATCHDOG_MS})
endif()
target_link_libraries(ota_bootloader
	pico_stdlib hardware_flash hardware_sync hardware_watchdog hardware_uart)
pico_enable_stdio_uart(ota_bootloader 1)
pico_enable_stdio_usb(ota_bootloader 0)
set_source_files_properties(main.c ../crc32.c ../image.c ../select.c ../state.c ../pico/flash.c
	PROPERTIES COMPILE_OPTIONS "${OTA_WARNINGS}")
pico_set_linker_script(ota_bootloader ${OTA_LINKER_SCRIPT_BOOT})

# What goes to the start of the flash. The state after it is erased, so that
# flashing it all by cable starts from slot A.
add_custom_command(OUTPUT ${OTA_BOOTLOADER_BIN}
	COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xff --pad-to ${OTA_SLOT_A_ADDRESS}
		$<TARGET_FILE:ota_bootloader> ${OTA_BOOTLOADER_BIN}
	DEPENDS ota_bootloader
	VERBATIM
)
add_custom_target(ota_bootloader_bin DEPENDS ${OTA_BOOTLOADER_BIN})
