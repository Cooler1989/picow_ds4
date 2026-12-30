add_executable(picow_ds4
	main.c
	bt_hid.c
)

set(DS4_MAC "A4:AE:11:8C:7B:9C" CACHE STRING
	"Bluetooth address of the controller to connect to (XX:XX:XX:XX:XX:XX)")
if (NOT DS4_MAC MATCHES "^([0-9A-Fa-f][0-9A-Fa-f]:)*[0-9A-Fa-f][0-9A-Fa-f]$"
    OR NOT DS4_MAC MATCHES "^.................$")
	message(FATAL_ERROR "DS4_MAC='${DS4_MAC}' is not a XX:XX:XX:XX:XX:XX address")
endif()
set_source_files_properties(bt_hid.c PROPERTIES
	COMPILE_DEFINITIONS "DS4_MAC=\"${DS4_MAC}\""
)
message(STATUS "Controller address (DS4_MAC): ${DS4_MAC}")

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
	pico_btstack_cyw43
	pico_multicore
)

option(PICOW_DS4_BT_LOG "Dump HCI traffic and btstack info logs to stdio" OFF)
if (PICOW_DS4_BT_LOG)
	target_compile_definitions(picow_ds4 PRIVATE WANT_HCI_DUMP=1 ENABLE_LOG_INFO=1)
endif()

option(PICOW_DS4_TEST "Bench test firmware, see docs/drive-test.md" OFF)
if (PICOW_DS4_TEST)
	target_sources(picow_ds4 PRIVATE drive_test.c)
	set_source_files_properties(drive_test.c PROPERTIES
		COMPILE_OPTIONS "${PICOW_DS4_WARNINGS}"
	)
	pico_generate_pio_header(picow_ds4 ${CMAKE_CURRENT_LIST_DIR}/pulse_measure.pio)
	target_link_libraries(picow_ds4 hardware_pio hardware_uart hardware_clocks pico_sync)
	# The test telemetry replaces the status line
	target_compile_definitions(picow_ds4 PRIVATE PICOW_DS4_TEST=1 STATUS_PRINT_EVERY=0)
endif()

pico_add_extra_outputs(picow_ds4)
