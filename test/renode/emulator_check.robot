*** Settings ***
Suite Setup     Renode Suite Setup
Suite Teardown  Renode Suite Teardown
Test Teardown   Renode Test Teardown
Test Timeout    120 seconds
Resource        ${CURDIR}/common.resource

*** Test Cases ***
Emulator Models What The Update Needs
    Create Pico
    Execute Command             sysbus LoadELF @${BUILD}/emulator_check.elf
    Start From Boot ROM
    Wait For Line On Uart       first start                 timeout=3
    Wait For Line On Uart       core 1 runs: ok             timeout=3
    Wait For Line On Uart       erase: ok                   timeout=3
    Wait For Line On Uart       program: ok                 timeout=3
    Wait For Line On Uart       other pages untouched: ok   timeout=3
    Wait For Line On Uart       core 1 still runs: ok       timeout=3
    Wait For Line On Uart       flag after reboot: ok       timeout=3
    Wait For Line On Uart       flash after reboot: ok      timeout=3
    Wait For Line On Uart       watchdog timeout: ok        timeout=3
    Wait For Line On Uart       emulator check done         timeout=3
