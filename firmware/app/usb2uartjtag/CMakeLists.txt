set(BSP_COMMON_DIR ${CMAKE_SOURCE_DIR}/bsp/bsp_common)
set(TARGET_REQUIRED_LIBS usb_stack)
set(TARGET_REQUIRED_SRCS ${BSP_COMMON_DIR}/usb/usb_dc.c
                        ${CMAKE_CURRENT_LIST_DIR}/usbd_ftdi.c
                        ${CMAKE_CURRENT_LIST_DIR}/ftdi_ep.c
                        ${CMAKE_CURRENT_LIST_DIR}/uart_interface.c
                        ${CMAKE_CURRENT_LIST_DIR}/jtag_process.c
                        ${CMAKE_CURRENT_LIST_DIR}/mpsse.c
                        ${CMAKE_CURRENT_LIST_DIR}/jtag_gpio.c
                        ${CMAKE_CURRENT_LIST_DIR}/usb_descriptor.c)
# Boards whose JTAG TCK/TDI/TDO pads are SPI0 SCLK/MOSI/MISO shift bytes by SPI.
if(BOARD STREQUAL "bl702_debugger_1k" OR BOARD STREQUAL "bl702_debugger_4k")
    list(APPEND TARGET_REQUIRED_SRCS ${CMAKE_CURRENT_LIST_DIR}/jtag_port_spi.c)
else()
    list(APPEND TARGET_REQUIRED_SRCS ${CMAKE_CURRENT_LIST_DIR}/jtag_port_gpio.c)
endif()
set(mains main.c)
generate_bin()


