# Small programs that run in the emulator (scripts/test-renode.sh). They use
# the plain Pico board: the emulator has no Wi-Fi chip.
cmake_minimum_required(VERSION 3.13)

include(${CMAKE_CURRENT_LIST_DIR}/../../../pico_sdk_import.cmake)

project(ota_renode_tests C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_compile_options(-Wall -Wextra -Werror)

# Does the emulator do what the OTA update needs?
add_executable(emulator_check emulator_check.c)
target_link_libraries(emulator_check
	pico_stdlib pico_multicore pico_flash hardware_exception hardware_flash hardware_watchdog)

# A stand-in for the car's firmware, with the real bootloader and OTA code
# Emulating the usual 8 s takes half a minute
add_compile_definitions(OTA_TRIAL_WATCHDOG_MS=200)
include(${CMAKE_CURRENT_LIST_DIR}/../../../ota/ota.cmake)
foreach(version old new)
	foreach(slot A B)
		string(TOLOWER ota_${version}_${slot} target)
		add_executable(${target} ota_app.c)
		target_link_libraries(${target} pico_stdlib pico_multicore)
		ota_slot_target(${target} ${slot} ${version})
		pico_add_extra_outputs(${target})
	endforeach()
endforeach()
ota_update_file(${CMAKE_CURRENT_BINARY_DIR}/new.ota ota_new_a ota_new_b)
