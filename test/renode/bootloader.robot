*** Settings ***
Suite Setup     Renode Suite Setup
Suite Teardown  Renode Suite Teardown
Test Setup      Flash Both Slots
Test Teardown   Renode Test Teardown
Test Timeout    60 seconds
Resource        ${CURDIR}/common.resource

*** Variables ***
${SLOT_B}       0x10104000

*** Keywords ***
Flash Both Slots
    Create Pico
    # A erased flash chip, not zeros
    Execute Command             sysbus LoadBinary @${BUILD}/erased.bin 0x10000000
    # Slot A's file includes the bootloader
    Execute Command             sysbus LoadELF @${BUILD}/ota_app_a.elf
    Execute Command             sysbus LoadBinary @${BUILD}/ota_app_b.slot.bin ${SLOT_B}

Press
    [Arguments]                 ${key}
    Execute Command             sysbus.uart0 WriteChar ${{ord($key)}}

Expect Start
    [Arguments]                 ${what}
    Wait For Line On Uart       app: slot ${what}$      treatAsRegex=true    timeout=10
    Wait For Line On Uart       ready                   timeout=3

Damage
    [Arguments]                 ${address}
    Execute Command             sysbus WriteDoubleWord ${address} 0x12345678

*** Test Cases ***
Freshly Flashed Board Starts Slot A
    Start From Boot ROM
    Wait For Line On Uart       boot: slot A            timeout=5
    Expect Start                A

Damaged Slot Is Not Started
    Damage                      0x1000B000
    Start From Boot ROM
    Expect Start                B

No Firmware At All
    Damage                      0x1000B000
    Damage                      0x10105000
    Start From Boot ROM
    Wait For Line On Uart       boot: no firmware       timeout=5

New Firmware Is Kept Once Confirmed
    Start From Boot ROM
    Expect Start                A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    Press                       r
    Expect Start                B, on trial
    Press                       c
    Wait For Line On Uart       confirmed: yes          timeout=3
    FOR    ${i}    IN RANGE    5
        Press                   r
        Expect Start            B
    END

Old Firmware Returns After Three Unconfirmed Starts
    Start From Boot ROM
    Expect Start                A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    FOR    ${i}    IN RANGE    3
        Press                   r
        Expect Start            B, on trial
    END
    Press                       r
    Expect Start                A
    Press                       r
    Expect Start                A

New Firmware That Hangs Is Replaced
    Start From Boot ROM
    Expect Start                A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    Press                       r
    # Nobody feeds the watchdog: it starts three times
    Expect Start                B, on trial
    Expect Start                B, on trial
    Expect Start                B, on trial
    Expect Start                A

New Firmware Damaged Before Its First Start
    Start From Boot ROM
    Expect Start                A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    Damage                      0x10105000
    Press                       r
    Expect Start                A

Update Mode Lasts For One Start
    Start From Boot ROM
    Expect Start                A
    Press                       u
    Expect Start                A, UPDATE MODE
    Press                       r
    Expect Start                A
