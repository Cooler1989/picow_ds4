add_executable(picow_ds4
	main.c
	bt_hid.c
)

# Extra warnings for this project's own sources only (the SDK and btstack
# sources are compiled into this target too, so don't use target options).
option(PICOW_DS4_WERROR "Treat warnings in picow_ds4 sources as errors" OFF)
set(PICOW_DS4_WARNINGS -Wall -Wextra)
if (PICOW_DS4_WERROR)
	list(APPEND PICOW_DS4_WARNINGS -Werror)
endif()
set_source_files_properties(main.c bt_hid.c PROPERTIES
	COMPILE_OPTIONS "${PICOW_DS4_WARNINGS}"
)

pico_enable_stdio_uart(picow_ds4 1)
pico_enable_stdio_semihosting(picow_ds4 0)

target_include_directories(picow_ds4 PRIVATE
	${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(picow_ds4
	hardware_pwm
	hardware_watchdog
	hardware_gpio
	pico_stdlib
	pico_cyw43_arch_none
        pico_btstack_classic
        pico_btstack_ble
        pico_btstack_cyw43
	pico_multicore
)

pico_add_extra_outputs(picow_ds4)
