cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD waveshare_rp2040_zero CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(usbcomcross C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(usbcomcross
    main.c
    usb_descriptors.c
)

pico_generate_pio_header(usbcomcross ${CMAKE_CURRENT_LIST_DIR}/ws2812.pio)

target_include_directories(usbcomcross PRIVATE ${CMAKE_CURRENT_LIST_DIR})

target_link_libraries(usbcomcross
    pico_stdlib
    pico_unique_id
    hardware_pio
    hardware_uart
    hardware_watchdog
    tinyusb_device
)

# Both UARTs are taken by the bridge, and USB by the three CDCs of the firmware:
# there is nothing to attach stdio to.
# Everything the firmware reports goes to the control CDC (main.c, ctl_*).
pico_enable_stdio_usb(usbcomcross 0)
pico_enable_stdio_uart(usbcomcross 0)

pico_add_extra_outputs(usbcomcross)
