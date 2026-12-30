# Firmware that can be updated over the air: a bootloader and two slots.
# Include after pico_sdk_init(), then for each firmware:
#
#   ota_slot_target(<target> A|B [version])    the default version is from git
#   ota_net_sources(<target>)                  the update page, needs lwIP
#   ota_update_file(<file.ota> <target for A> <target for B>)
#
# Slot A's .elf and .uf2 also contain the bootloader: flash those by cable.
# <target>.slot.bin is what goes into a slot.

set(OTA_DIR ${CMAKE_CURRENT_LIST_DIR})
set(OTA_WARNINGS -Wall -Wextra)
if (PICOW_DS4_WERROR)
	list(APPEND OTA_WARNINGS -Werror)
endif()
set(OTA_BOOTLOADER_BIN ${CMAKE_CURRENT_BINARY_DIR}/ota_bootloader_padded.bin)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

file(STRINGS ${OTA_DIR}/layout.h ota_layout REGEX "^#define OTA_[A-Z_]+ +0x")
foreach(line IN LISTS ota_layout)
	string(REGEX MATCH "^#define (OTA_[A-Z_]+) +(0x[0-9A-F]+)" line "${line}")
	set(${CMAKE_MATCH_1} ${CMAKE_MATCH_2})
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${OTA_DIR}/layout.h)
math(EXPR OTA_SLOT_A_ADDRESS "0x10000000 + ${OTA_SLOT_A_OFFSET}" OUTPUT_FORMAT HEXADECIMAL)
math(EXPR OTA_SLOT_B_ADDRESS "0x10000000 + ${OTA_SLOT_B_OFFSET}" OUTPUT_FORMAT HEXADECIMAL)

# The SDK's linker script, with other addresses
file(READ ${PICO_SDK_PATH}/src/rp2_common/pico_standard_link/memmap_default.ld ota_default_script)
set(ota_flash_region "FLASH(rx) : ORIGIN = 0x10000000, LENGTH = 2048k")
set(ota_boot2_regex "\\.boot2 : {.*\"ERROR: Pico second stage bootloader must be 256 bytes in size\"\\)")
string(FIND "${ota_default_script}" "${ota_flash_region}" ota_found)
if (ota_found EQUAL -1 OR NOT ota_default_script MATCHES "${ota_boot2_regex}")
	message(FATAL_ERROR "This pico-sdk's memmap_default.ld is not what ota/ota.cmake expects")
endif()

function(ota_linker_script file region)
	string(REPLACE "${ota_flash_region}" "${region}" script "${ota_default_script}")
	if (ARGC GREATER 2)
		string(REGEX REPLACE "${ota_boot2_regex}" "${ARGV2}" script "${script}")
	endif()
	file(CONFIGURE OUTPUT ${file} CONTENT "${script}" @ONLY)
endfunction()

set(ota_header_section ".ota_header : {
        __ota_header = .;
        KEEP (*(.ota_header))
    } > FLASH
    /DISCARD/ : { *(.boot2) }")
set(OTA_LINKER_SCRIPT_BOOT ${CMAKE_CURRENT_BINARY_DIR}/ota_boot.ld)
ota_linker_script(${OTA_LINKER_SCRIPT_BOOT}
	"FLASH(rx) : ORIGIN = 0x10000000, LENGTH = ${OTA_STATE_OFFSET}")
ota_linker_script(${CMAKE_CURRENT_BINARY_DIR}/ota_slot_a.ld
	"BOOT(rx) : ORIGIN = 0x10000000, LENGTH = ${OTA_SLOT_A_OFFSET}
    FLASH(rx) : ORIGIN = ${OTA_SLOT_A_ADDRESS}, LENGTH = ${OTA_SLOT_SIZE}"
	".ota_bootloader : { KEEP (*(.ota_bootloader)) } > BOOT
    ${ota_header_section}")
ota_linker_script(${CMAKE_CURRENT_BINARY_DIR}/ota_slot_b.ld
	"FLASH(rx) : ORIGIN = ${OTA_SLOT_B_ADDRESS}, LENGTH = ${OTA_SLOT_SIZE}"
	"${ota_header_section}")
set(OTA_LINKER_SCRIPT_A ${CMAKE_CURRENT_BINARY_DIR}/ota_slot_a.ld)
set(OTA_LINKER_SCRIPT_B ${CMAKE_CURRENT_BINARY_DIR}/ota_slot_b.ld)

add_subdirectory(${OTA_DIR}/boot ${CMAKE_CURRENT_BINARY_DIR}/ota_boot)

# The OTA code for the firmware's side
set(OTA_APP_SOURCES
	${OTA_DIR}/crc32.c
	${OTA_DIR}/image.c
	${OTA_DIR}/state.c
	${OTA_DIR}/writer.c
	${OTA_DIR}/pico/app.c
	${OTA_DIR}/pico/flash.c
)

function(ota_slot_target target slot)
	string(TOLOWER ${slot} lower)
	target_sources(${target} PRIVATE ${OTA_APP_SOURCES} ${OTA_DIR}/slot_${lower}.S)
	set_source_files_properties(${OTA_APP_SOURCES} PROPERTIES COMPILE_OPTIONS "${OTA_WARNINGS}")
	target_include_directories(${target} PRIVATE ${OTA_DIR} ${OTA_DIR}/pico)
	target_link_libraries(${target}
		pico_flash hardware_exception hardware_flash hardware_sync hardware_watchdog)
	pico_set_linker_script(${target} ${OTA_LINKER_SCRIPT_${slot}})
	if (slot STREQUAL A)
		add_dependencies(${target} ota_bootloader_bin)
		set_source_files_properties(${OTA_DIR}/slot_a.S PROPERTIES
			COMPILE_DEFINITIONS "OTA_BOOTLOADER_BIN=\"${OTA_BOOTLOADER_BIN}\""
			OBJECT_DEPENDS ${OTA_BOOTLOADER_BIN})
	endif()
	set(version)
	if (ARGC GREATER 2)
		set(version --version ${ARGV2})
	endif()
	# Before pico_add_extra_outputs(), which converts the finished file
	add_custom_command(TARGET ${target} POST_BUILD
		COMMAND ${Python3_EXECUTABLE} ${OTA_DIR}/../tools/ota_image.py seal ${version}
			--address ${OTA_SLOT_${slot}_ADDRESS} $<TARGET_FILE:${target}>
			$<TARGET_FILE_DIR:${target}>/${target}.slot.bin
		VERBATIM
	)
endfunction()

# The update page and its servers, for a target with lwIP
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/ota_page/page.h
	COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/ota_page
	COMMAND ${Python3_EXECUTABLE} ${OTA_DIR}/../tools/embed_file.py ${OTA_DIR}/net/page.html
		${CMAKE_CURRENT_BINARY_DIR}/ota_page/page.h ota_page
	DEPENDS ${OTA_DIR}/net/page.html ${OTA_DIR}/../tools/embed_file.py
	VERBATIM
)
add_custom_target(ota_page DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/ota_page/page.h)

function(ota_net_sources target)
	set(sources ${OTA_DIR}/net/http.c ${OTA_DIR}/net/server.c)
	target_sources(${target} PRIVATE ${sources} ${OTA_DIR}/net/dhcpserver.c)
	set_source_files_properties(${sources} PROPERTIES COMPILE_OPTIONS "${OTA_WARNINGS}")
	target_include_directories(${target} PRIVATE ${OTA_DIR}/net ${CMAKE_CURRENT_BINARY_DIR}/ota_page)
	add_dependencies(${target} ota_page)
endfunction()

function(ota_update_file file target_a target_b)
	set(images)
	foreach(target ${target_a} ${target_b})
		list(APPEND images $<TARGET_FILE_DIR:${target}>/${target}.slot.bin)
	endforeach()
	add_custom_command(OUTPUT ${file}
		COMMAND ${Python3_EXECUTABLE} ${OTA_DIR}/../tools/ota_image.py pack ${file} ${images}
		DEPENDS ${target_a} ${target_b} ${OTA_DIR}/../tools/ota_image.py
		VERBATIM
	)
	get_filename_component(name ${file} NAME)
	add_custom_target(${name} ALL DEPENDS ${file})
endfunction()
