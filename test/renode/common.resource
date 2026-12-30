*** Settings ***
Library         OperatingSystem

*** Variables ***
${MODEL}        /opt/model
${BUILD}        %{OTA_TEST_BUILD}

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
