*** Settings ***
Library         OperatingSystem

*** Variables ***
${MODEL}        /opt/model
${BUILD}        %{OTA_TEST_BUILD}
${SLOT_B}       0x10104000

*** Keywords ***
Create Pico
    Execute Command             $machine_name="pico"
    Execute Command             include @${MODEL}/boards/initialize_raspberry_pico.resc
    Execute Command             emulation SetGlobalQuantum "0.0001"
    Create Terminal Tester      sysbus.uart0    defaultPauseEmulation=true

Start From Boot ROM
    Execute Command             sysbus.cpu0 VectorTableOffset 0x00000000
    Execute Command             sysbus.cpu1 VectorTableOffset 0x00000000
    Start Emulation

Flash Both Slots
    Create Pico
    # An erased flash chip, not zeros
    Execute Command             sysbus LoadBinary @${BUILD}/erased.bin 0x10000000
    # Slot A's file includes the bootloader
    Execute Command             sysbus LoadELF @${BUILD}/ota_old_a.elf
    Execute Command             sysbus LoadBinary @${BUILD}/ota_old_b.slot.bin ${SLOT_B}

Press
    [Arguments]                 ${key}
    Execute Command             sysbus.uart0 WriteChar ${{ord($key)}}

Expect Start
    [Arguments]                 ${what}
    Wait For Line On Uart       app: ${what}$      treatAsRegex=true    timeout=10
    Wait For Line On Uart       ready                   timeout=3

Damage
    [Arguments]                 ${address}
    Execute Command             sysbus WriteDoubleWord ${address} 0x12345678
