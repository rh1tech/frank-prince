# frank-prince: Prince of Persia (SDLPoP, src/sdlpop) on frank-sdk. See build.sh, release.sh.
cmake_minimum_required(VERSION 3.19)

# The board: every frank-sdk board with a picture (frank-sdk/boards/*.yaml)
set(PRINCE_BOARDS M1 M2 NA NB FZ FN Z0 OP TW AF OL PB)
set(FRANK_BOARD "M2" CACHE STRING "Board: ${PRINCE_BOARDS}")
string(TOUPPER "${FRANK_BOARD}" FRANK_BOARD)
if(NOT FRANK_BOARD IN_LIST PRINCE_BOARDS)
    message(FATAL_ERROR "frank-prince: FRANK_BOARD must be one of ${PRINCE_BOARDS}")
endif()

# frank-sdk: the submodule, or a checkout next to it while both change
set(FRANK_SDK_PATH "${CMAKE_CURRENT_LIST_DIR}/frank-sdk" CACHE PATH "frank-sdk checkout")

# The USB ports. Where the native port is the only USB host it is the
# keyboard's, mouse's and pads': no console on M1/M2/OP/PB (their UART0 pins
# are a PS/2 port), the UART on NA/NB/TW/OL. A bench build takes
# -DFRANK_CONSOLE=usb (the native port is then the console, PS/2 the
# keyboard). Z0, FN, FZ, AF keep the SDK's choice: the console on the native
# port, the host on PIO-USB.
if(NOT DEFINED FRANK_CONSOLE)
    if(FRANK_BOARD MATCHES "^(M1|M2|OP|PB)$")
        set(FRANK_CONSOLE none CACHE STRING "Console: usb, uart or none")
    elseif(FRANK_BOARD MATCHES "^(NA|NB|TW|OL)$")
        set(FRANK_CONSOLE uart CACHE STRING "Console: usb, uart or none")
    endif()
endif()
if(NOT DEFINED FRANK_USB_HOST AND FRANK_BOARD MATCHES "^(M1|M2|OP|PB|NA|NB|TW|OL)$")
    if(FRANK_CONSOLE STREQUAL "usb")
        set(FRANK_USB_HOST none CACHE STRING "USB host: native, pio or none")
    else()
        set(FRANK_USB_HOST native CACHE STRING "USB host: native, pio or none")
    endif()
endif()

include(${FRANK_SDK_PATH}/cmake/board.cmake)

# The picture: HDMI everywhere, VGA on M1, M2, OP and PB, composite on M2,
# the one-pin composite (cvbs) on PB
set(FRANK_VIDEO_OUT "hdmi" CACHE STRING "Video output: hdmi, vga, composite or cvbs")
if(FRANK_VIDEO_OUT STREQUAL "vga" AND NOT FRANK_BOARD MATCHES "^(M1|M2|OP|PB)$")
    message(FATAL_ERROR "frank-prince: VGA is on M1, M2, OP and PB")
endif()
if(FRANK_VIDEO_OUT STREQUAL "cvbs" AND NOT FRANK_BOARD STREQUAL "PB")
    message(FATAL_ERROR "frank-prince: the one-pin composite (cvbs) is on PB")
endif()
if(FRANK_VIDEO_OUT STREQUAL "composite" AND NOT FRANK_BOARD STREQUAL "M2")
    message(FATAL_ERROR "frank-prince: composite is on M2")
endif()
if(FRANK_HDMI_BACKEND STREQUAL "murm")
    message(FATAL_ERROR "frank-prince: no murm images: its DVI has no 640x480 for the menus (the HDMI image is DVI unless the sound is on HDMI)")
endif()

# The clocks: 378 MHz at least, 504 by default. The image starts at the safe
# ones, 504 / 66 / 66 MHz (CPU / PSRAM / flash; not 378: many TVs take no HDMI from it); the settings' (504 / 126 /
# 126) are put to work at the start (src/prince_cfg.c). PIO HDMI wants a
# multiple of 252: 504 only. Composite is 504 only (frank-sdk
# docs/gotchas/composite-504-only.md), the one-pin composite 501.
set(PRINCE_CPU_FIXED 0)
if(FRANK_VIDEO_OUT STREQUAL "composite")
    set(CPU_SPEED 504)
    set(PRINCE_CPU_FIXED 1)
elseif(FRANK_VIDEO_OUT STREQUAL "cvbs")
    set(CPU_SPEED 501)
    set(FRANK_CPU_MHZ 501)   # frank-sdk's, which takes 315 unless told
    set(PRINCE_CPU_FIXED 1)
elseif(FRANK_VIDEO_OUT STREQUAL "hdmi" AND (FRANK_HDMI_BACKEND STREQUAL "pio" OR FRANK_BOARD MATCHES "^(M1|Z0)$"))
    set(CPU_SPEED 504)
    set(PRINCE_CPU_FIXED 1)
else()
    set(CPU_SPEED 504)
endif()
if(CPU_SPEED GREATER_EQUAL 500)
    set(CPU_VOLTAGE "VREG_VOLTAGE_1_65")
else()
    set(CPU_VOLTAGE "VREG_VOLTAGE_1_50")
endif()
message(STATUS "frank-prince: ${FRANK_BOARD}, ${FRANK_VIDEO_OUT}, ${CPU_SPEED} MHz")

# -DPRINCE_BENCH=1: the time each picture takes, to the console
set(PRINCE_BENCH 0 CACHE STRING "Speed lines on the console")

# version.txt: "2 0" is 2.00
file(READ "${CMAKE_CURRENT_LIST_DIR}/version.txt" _v)
string(REGEX MATCHALL "[0-9]+" _v "${_v}")
list(GET _v 0 _major)
list(GET _v 1 _minor)
math(EXPR _minor "${_minor}")
if(_minor LESS 10)
    set(_minor "0${_minor}")
endif()
set(FRANK_VERSION "${_major}.${_minor}")

include(${FRANK_SDK_PATH}/pico_sdk_import.cmake)
project(frank-prince C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()
add_subdirectory(${FRANK_SDK_PATH} frank-sdk)

# ---- the engine: its .bss is the game block (src/prince_mem.h) ----
file(GLOB ENGINE_SOURCES src/sdlpop/*.c)
add_library(prince_engine OBJECT ${ENGINE_SOURCES} src/prince_pic.c src/prince_glue.c src/prince_seg009.c)
target_include_directories(prince_engine PRIVATE src src/sdl src/sdlpop
    $<TARGET_PROPERTY:pico_rand_headers,INTERFACE_INCLUDE_DIRECTORIES>)
set(ENGINE_DEFS FRANK_PRINCE=1 STB_VORBIS_NO_PUSHDATA_API=1 STB_VORBIS_NO_STDIO=1)
target_compile_definitions(prince_engine PRIVATE ${ENGINE_DEFS})
target_link_libraries(prince_engine PRIVATE pico_stdlib_headers pico_rand_headers)
target_compile_options(prince_engine PRIVATE -O3 -fwrapv -Wno-format-truncation -Wno-stringop-truncation -Wno-pointer-sign)

add_executable(frank-prince
    src/main.c src/prince_cfg.c src/prince_files.c src/prince_games.c src/prince_input.c src/prince_mem.c src/prince_png.c src/prince_sdcache.c
    src/prince_sound.c src/prince_ui.c src/prince_video.c src/ui_hal_pico.c src/font6x8.c
    src/opl/emu8950.c src/opl/slot_render.cpp
    src/ui/browser.c src/ui/browser_view.c src/ui/fonts.c src/ui/gfx.c src/ui/ingame.c src/ui/palette.c
    src/ui/settings_ui.c src/ui/theme.c src/ui/ui_core.c src/ui/welcome.c src/ui/princelogo.c
    $<TARGET_OBJECTS:prince_engine>)
target_include_directories(frank-prince PRIVATE src src/sdl src/sdlpop src/opl src/ui src/ui/fonts)
target_compile_options(frank-prince PRIVATE -O3 $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>)

# AF has no SRAM for the CRT look's tables
set(PRINCE_CRT 1)
if(FRANK_BOARD STREQUAL "AF")
    set(PRINCE_CRT 0)
endif()
target_compile_definitions(frank-prince PRIVATE
    ${ENGINE_DEFS}
    EMU8950_NO_WAVE_TABLE_MAP=1 EMU8950_NO_TLL=1 EMU8950_NO_FLOAT=1 EMU8950_NO_TIMER=1 EMU8950_NO_TEST_FLAG=1
    EMU8950_SIMPLER_NOISE=1 EMU8950_SHORT_NOISE_UPDATE_CHECK=1 EMU8950_LINEAR_SKIP=1
    EMU8950_LINEAR_END_OF_NOTE_OPTIMIZATION=1 EMU8950_NO_PERCUSSION_MODE=1 EMU8950_LINEAR=1 EMU8950_ASM=0
    EMU8950_SLOT_RENDER=1 EMU8950_NO_RATECONV=1 USE_EMU8950_OPL=1
    FRANK_VERSION="${FRANK_VERSION}"
    PICO_ON_DEVICE=1
    PICO_MALLOC_PANIC=0
    PICO_CORE1_STACK_SIZE=0
    FRANK_CPU_MHZ=${CPU_SPEED}
    FRANK_VREG=${CPU_VOLTAGE}
    FRANK_PSRAM_MHZ=66
    FRANK_FLASH_MHZ=66
    PRINCE_CPU_FIXED=${PRINCE_CPU_FIXED}
    PRINCE_BENCH=${PRINCE_BENCH}
    FRANK_AUDIO_RING=2048
    FRANK_HDMI_AUDIO_RING=2048
    FRANK_CORE1_STACK=4096      # the picture's interrupt and the sound
    FRANK_VIDEO_CRT=${PRINCE_CRT}
    FRANK_CONSOLE_LINE=128)
target_link_libraries(frank-prince
    pico_stdlib pico_multicore pico_rand pico_sync hardware_clocks hardware_dma hardware_pio hardware_irq hardware_interp
    hardware_exception hardware_flash frank_video frank_audio frank_storage frank_input)

set(PRINCE_OUT_NAME ${FRANK_VIDEO_OUT})
if(FRANK_VIDEO_OUT STREQUAL "vga" AND FRANK_VGA_BACKEND STREQUAL "pio")
    set(PRINCE_OUT_NAME vgapio)
endif()
frank_firmware(frank-prince NAME prince_${PRINCE_OUT_NAME})
frank_linker_script(frank-prince STACK_KB 8 BSS_OVERLAY prince_engine)

# the game block's marks round the engine's .bss
set(_ld_file ${CMAKE_CURRENT_BINARY_DIR}/frank-prince_memmap_frank.ld)
file(READ ${_ld_file} _ld)
set(_from "        .bss.prince_engine {
            *prince_engine.dir*(.bss*)
            *prince_engine.dir*(COMMON)
            *prince_engine.dir*(.sbss*)
")
string(FIND "${_ld}" "${_from}" _at)
if(_at LESS 0)
    message(FATAL_ERROR "frank-prince: the game block: the SDK's linker script no longer has it as expected")
endif()
string(REPLACE "${_from}" "        .bss.prince_engine {
            . = ALIGN(8);
            __prince_block_start__ = .;
            *prince_engine.dir*(.bss*)
            *prince_engine.dir*(COMMON)
            *prince_engine.dir*(.sbss*)
            . = ALIGN(8);
            __prince_block_end__ = .;
" _ld "${_ld}")
string(APPEND _ld "
ASSERT(__prince_block_end__ - __prince_block_start__ >= 640 * 480 + 28 * 1024, \"frank-prince: the game block is smaller than the menus' screen\")
")
file(WRITE ${_ld_file} "${_ld}")
target_link_options(frank-prince PRIVATE -Wl,-Map=frank-prince.map -Wl,--gc-sections
    -Wl,--wrap=disk_read -Wl,--wrap=disk_write -Wl,--wrap=disk_initialize)   # src/prince_sdcache.c
# the bench console's characters are keys (prince_input.c); ~BOOT~ ~RST~ ~C~ are the SDK's
frank_console_wrap_getchar(frank-prince)
