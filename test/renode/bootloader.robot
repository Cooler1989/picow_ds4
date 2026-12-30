*** Settings ***
Suite Setup     Renode Suite Setup
Suite Teardown  Renode Suite Teardown
Test Setup      Flash Both Slots
Test Teardown   Renode Test Teardown
Test Timeout    60 seconds
Resource        ${CURDIR}/common.resource

*** Test Cases ***
Freshly Flashed Board Starts Slot A
    Start From Boot ROM
    Wait For Line On Uart       boot: slot A            timeout=5
    Expect Start                old, slot A

Damaged Slot Is Not Started
    Damage                      0x1000B000
    Start From Boot ROM
    Expect Start                old, slot B

No Firmware At All
    Damage                      0x1000B000
    Damage                      0x10105000
    Start From Boot ROM
    Wait For Line On Uart       boot: no firmware       timeout=5

New Firmware Is Kept Once Confirmed
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    Press                       r
    Expect Start                old, slot B, on trial
    Press                       c
    Wait For Line On Uart       confirmed: yes          timeout=3
    FOR    ${i}    IN RANGE    5
        Press                   r
        Expect Start            old, slot B
    END

Old Firmware Returns After Three Unconfirmed Starts
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    FOR    ${i}    IN RANGE    3
        Press                   r
        Expect Start            old, slot B, on trial
    END
    Press                       r
    Expect Start                old, slot A
    Press                       r
    Expect Start                old, slot A

New Firmware Damaged Before Its First Start
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    Damage                      0x10105000
    Press                       r
    Expect Start                old, slot A

Update Mode Lasts For One Start
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       u
    Expect Start                old, slot A, UPDATE MODE
    Press                       r
    Expect Start                old, slot A
