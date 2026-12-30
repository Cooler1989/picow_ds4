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
