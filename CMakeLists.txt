# RP2040 emulator
#   cmake -B build && cmake --build build --config Release
cmake_minimum_required(VERSION 3.13)
project(rp2040emu C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if (NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

file(GLOB EMU_SOURCES ${CMAKE_CURRENT_LIST_DIR}/src/*.c)
add_executable(rp2040emu ${EMU_SOURCES})

if (MSVC)
    target_compile_options(rp2040emu PRIVATE /W3 /D_CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(rp2040emu PRIVATE -Wall -Wextra -Wno-unused-parameter)
    target_link_libraries(rp2040emu m)
endif()
