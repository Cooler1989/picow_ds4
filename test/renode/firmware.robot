*** Comments ***
The car's real firmware. The emulator has no Wi-Fi and Bluetooth chip, so the
firmware never gets past starting it: just what an update must recover from.

*** Settings ***
Suite Setup     Renode Suite Setup
Suite Teardown  Renode Suite Teardown
Test Setup      Flash Car
Test Teardown   Renode Test Teardown
Test Timeout    100 seconds
Resource        ${CURDIR}/common.resource

*** Variables ***
${CAR}          ${BUILD}/car/src
# Address, and the record with "slot B, on trial, 3 starts left"
${STATE}        0x10008000

# Not in the model. The SDK's random numbers need an unused bus counter (0x1f).
${BUSCTRL}      busctrl: Python.PythonPeripheral @ sysbus 0x40030000 { size: 0x1000; initable: false; script: "request.Value = 0x1f" }

*** Keywords ***
Flash Car
    Create Pico
    Execute Command             machine LoadPlatformDescriptionFromString '${BUSCTRL}'
    Execute Command             sysbus LoadBinary @${BUILD}/erased.bin 0x10000000
    Execute Command             sysbus LoadELF @${CAR}/picow_ds4.elf
    Execute Command             sysbus LoadBinary @${CAR}/picow_ds4_b.slot.bin ${SLOT_B}

*** Test Cases ***
Real Firmware Without A Working Bluetooth Chip Is Replaced
    Execute Command             sysbus LoadBinary @${BUILD}/trial_b.bin ${STATE}
    Start From Boot ROM
    FOR    ${i}    IN RANGE    3
        Wait For Line On Uart   boot: slot B, .*, on trial    treatAsRegex=true    timeout=15
        Wait For Line On Uart   Hello, version .*, slot B     treatAsRegex=true    timeout=5
    END
    Wait For Line On Uart       boot: slot A            timeout=15
    Wait For Line On Uart       Hello, version .*, slot A     treatAsRegex=true    timeout=5
    # The confirmed one is not restarted, and does not crash either
    Should Not Be On Uart       PANIC                   timeout=0.3
