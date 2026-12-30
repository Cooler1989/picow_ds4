include(${CMAKE_CURRENT_LIST_DIR}/../ota/ota.cmake)

# The same firmware for both slots, see ota/. picow_ds4 is the one to flash by
# cable, picow_ds4.ota the one to install over the air.
set(PICOW_DS4_TARGETS picow_ds4 picow_ds4_b)
foreach(target IN LISTS PICOW_DS4_TARGETS)
	add_executable(${target}
		main.c
		bt_hid.c
		control_guard.c
		ota_mode.c
		ota_trigger.c
		output_guard.c
	)
endforeach()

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
set_source_files_properties(
	main.c bt_hid.c control_guard.c ota_mode.c ota_trigger.c output_guard.c PROPERTIES
	COMPILE_OPTIONS "${PICOW_DS4_WARNINGS}"
)

# The car's own Wi-Fi in the update mode. The password is made once and kept in a
# file, so that scripts/ota.sh and later builds know it too.
set(ota_wifi_conf ${PROJECT_SOURCE_DIR}/ota-wifi.conf)
if (NOT EXISTS ${ota_wifi_conf})
	string(RANDOM LENGTH 12 ALPHABET "abcdefghijkmnpqrstuvwxyz23456789" password)
	file(WRITE ${ota_wifi_conf} "SSID=picow-ds4\nPASSWORD=${password}\n")
	file(CHMOD ${ota_wifi_conf} PERMISSIONS OWNER_READ OWNER_WRITE)
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${ota_wifi_conf})
file(READ ${ota_wifi_conf} ota_wifi)
foreach(name SSID PASSWORD)
	if (NOT ota_wifi MATCHES "(^|\n)${name}=([^\n]*)")
		message(FATAL_ERROR "${ota_wifi_conf}: no ${name}=")
	endif()
	set(ota_wifi_${name} "${CMAKE_MATCH_2}")
	if (ota_wifi_${name} MATCHES "[^ -~]|[\"\\\\;]")
		message(FATAL_ERROR "${ota_wifi_conf}: ${name} must be ASCII, without \" \\ and ;")
	endif()
endforeach()
string(LENGTH "${ota_wifi_SSID}" ssid_length)
string(LENGTH "${ota_wifi_PASSWORD}" password_length)
if (ssid_length LESS 1 OR ssid_length GREATER 32 OR password_length LESS 8 OR password_length GREATER 63)
	message(FATAL_ERROR "${ota_wifi_conf}: SSID needs 1 to 32 characters, PASSWORD 8 to 63")
endif()
set_source_files_properties(ota_mode.c PROPERTIES COMPILE_DEFINITIONS
	"OTA_WIFI_SSID=\"${ota_wifi_SSID}\";OTA_WIFI_PASSWORD=\"${ota_wifi_PASSWORD}\"")
message(STATUS "Update Wi-Fi '${ota_wifi_SSID}', password in ${ota_wifi_conf}")

option(PICOW_DS4_BT_LOG "Dump HCI traffic and btstack info logs to stdio" OFF)
option(PICOW_DS4_TEST "Bench test firmware, see docs/drive-test.md" OFF)
if (PICOW_DS4_TEST)
	set_source_files_properties(drive_test.c PROPERTIES
		COMPILE_OPTIONS "${PICOW_DS4_WARNINGS}"
	)
endif()

foreach(target IN LISTS PICOW_DS4_TARGETS)
	pico_enable_stdio_uart(${target} 1)
	pico_enable_stdio_semihosting(${target} 0)

	target_include_directories(${target} PRIVATE
		${CMAKE_CURRENT_LIST_DIR}
	)
	# The network code runs in interrupts on top of the 2 KB default
	target_compile_definitions(${target} PRIVATE PICO_STACK_SIZE=0x1000)

	target_link_libraries(${target}
		hardware_dma
		hardware_pwm
		hardware_sync
		hardware_watchdog
		hardware_gpio
		pico_stdlib
		pico_cyw43_arch_lwip_threadsafe_background
		pico_btstack_classic
		pico_btstack_cyw43
		pico_multicore
	)
	ota_net_sources(${target})

	if (PICOW_DS4_BT_LOG)
		target_compile_definitions(${target} PRIVATE WANT_HCI_DUMP=1 ENABLE_LOG_INFO=1)
	endif()

	if (PICOW_DS4_TEST)
		target_sources(${target} PRIVATE drive_test.c)
		target_link_libraries(${target} hardware_pio hardware_uart hardware_clocks pico_sync)
		# The test telemetry replaces the status line
		target_compile_definitions(${target} PRIVATE PICOW_DS4_TEST=1 STATUS_PRINT_EVERY=0)
		file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/${target}_pio)
		pico_generate_pio_header(${target} ${CMAKE_CURRENT_LIST_DIR}/pulse_measure.pio
			OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/${target}_pio)
	endif()
endforeach()

ota_slot_target(picow_ds4 A)
ota_slot_target(picow_ds4_b B)
ota_update_file(${CMAKE_CURRENT_BINARY_DIR}/picow_ds4.ota picow_ds4 picow_ds4_b)
pico_add_extra_outputs(picow_ds4)
