# Test firmware for the RP2040 emulator, built with the official Pico SDK.
#   cmake -B build -DPICO_SDK_PATH=/path/to/pico-sdk && cmake --build build
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake OPTIONAL RESULT_VARIABLE SDK_IMPORT)
if (NOT SDK_IMPORT)
    include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)
endif()
project(rp2040emu_tests C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

# 1. hello: smallest possible UART program
add_executable(hello hello.c)
target_link_libraries(hello pico_stdlib)
pico_add_extra_outputs(hello)

# 2. blink: GPIO 25 (Pico LED) toggled with sleep_ms
add_executable(blink blink.c)
target_link_libraries(blink pico_stdlib)
pico_add_extra_outputs(blink)

# 3. selftest: exercises CPU, SIO, timer, IRQs, multicore, DMA, PWM, PIO, flash
add_executable(selftest selftest.c)
pico_generate_pio_header(selftest ${CMAKE_CURRENT_LIST_DIR}/selftest.pio)
target_link_libraries(selftest pico_stdlib pico_multicore hardware_pio hardware_dma
                      hardware_pwm hardware_interp hardware_flash hardware_watchdog hardware_sync)
pico_add_extra_outputs(selftest)

# 4. pio_ws2812: classic PIO side-set program, inspect with --vcd
add_executable(pio_ws2812 pio_ws2812.c)
pico_generate_pio_header(pio_ws2812 ${CMAKE_CURRENT_LIST_DIR}/ws2812.pio)
target_link_libraries(pio_ws2812 pico_stdlib hardware_pio)
pico_add_extra_outputs(pio_ws2812)

# 5. bench: CPU-bound loop, used to measure emulation speed
add_executable(bench bench.c)
target_link_libraries(bench pico_stdlib)
pico_add_extra_outputs(bench)

# 6. periph_test: UART/ADC/RTC/SPI/I2C/PWM/interp/DMA/NMI/IRQOVER checks
add_executable(periph_test periph_test.c)
target_link_libraries(periph_test pico_stdlib hardware_adc hardware_dma hardware_i2c hardware_interp
                      hardware_pwm hardware_rtc hardware_spi hardware_exception)
pico_add_extra_outputs(periph_test)

# 7. usb_hello: stdio over USB CDC (needs the tinyusb submodule in the SDK)
add_executable(usb_hello usb_hello.c)
target_link_libraries(usb_hello pico_stdlib)
pico_enable_stdio_usb(usb_hello 1)
pico_enable_stdio_uart(usb_hello 0)
pico_add_extra_outputs(usb_hello)

# 8. uart_echo: UART0 receive path (use --uart-in)
add_executable(uart_echo uart_echo.c)
target_link_libraries(uart_echo pico_stdlib)
pico_add_extra_outputs(uart_echo)

# gui_demo: firmware for the Lua workbench (gui/projects/demo.circuit)
add_executable(gui_demo gui_demo.c)
target_link_libraries(gui_demo pico_stdlib)
pico_add_extra_outputs(gui_demo)
