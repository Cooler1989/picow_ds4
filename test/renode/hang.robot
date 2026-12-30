*** Comments ***
On its own, because it takes longest: nothing happens until the watchdog bites

*** Settings ***
Suite Setup     Renode Suite Setup
Suite Teardown  Renode Suite Teardown
Test Setup      Flash Both Slots
Test Teardown   Renode Test Teardown
Test Timeout    60 seconds
Resource        ${CURDIR}/common.resource

*** Test Cases ***
New Firmware That Hangs Is Replaced
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       t
    Wait For Line On Uart       trial: ok               timeout=3
    Press                       r
    # Nobody feeds the watchdog: it starts three times
    Expect Start                old, slot B, on trial
    Expect Start                old, slot B, on trial
    Expect Start                old, slot B, on trial
    Expect Start                old, slot A
