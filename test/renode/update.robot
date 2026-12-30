*** Settings ***
Suite Setup     Renode Suite Setup
Suite Teardown  Renode Suite Teardown
Test Setup      Enter Update Mode
Test Teardown   Renode Test Teardown
Test Timeout    60 seconds
Resource        ${CURDIR}/common.resource

*** Variables ***
# FILE_ADDRESS in firmware/ota_app.c
${FILE}         0x20020000

*** Keywords ***
Enter Update Mode
    Flash Both Slots
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       u
    Expect Start                old, slot A, UPDATE MODE
    Execute Command             sysbus LoadBinary @${BUILD}/new.ota ${FILE}

*** Test Cases ***
Update Is Installed And Kept
    Press                       w
    Wait For Line On Uart       update: ok              timeout=20
    Press                       r
    Expect Start                new, slot B, on trial
    Press                       c
    Wait For Line On Uart       confirmed: yes          timeout=3
    Press                       r
    Expect Start                new, slot B

    # And the next one goes to the other slot
    Press                       u
    Expect Start                new, slot B, UPDATE MODE
    Execute Command             sysbus LoadBinary @${BUILD}/new.ota ${FILE}
    Press                       w
    Wait For Line On Uart       update: ok              timeout=20
    Press                       r
    Expect Start                new, slot A, on trial

Installed Update That Does Not Work Is Replaced
    Press                       w
    Wait For Line On Uart       update: ok              timeout=20
    FOR    ${i}    IN RANGE    3
        Press                   r
        Expect Start            new, slot B, on trial
    END
    Press                       r
    Expect Start                old, slot A

Power Lost While Writing
    Press                       w
    Wait For Line On Uart       received 35040          timeout=20
    Execute Command             machine Reset
    Start From Boot ROM
    Expect Start                old, slot A
    Press                       r
    Expect Start                old, slot A

Damaged File
    Execute Command             sysbus WriteDoubleWord 0x20029000 0x12345678
    Press                       w
    Wait For Line On Uart       update: The file is damaged    timeout=20
    Press                       r
    Expect Start                old, slot A
