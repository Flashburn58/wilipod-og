cmake_minimum_required(VERSION 3.13)

# RP2040 board header. Do NOT pass -DPICO_BOARD on the command line — that
# overrides this cached value and silently reverts to the wrong config.
set(PICO_BOARD freewili_og CACHE STRING "Board type" FORCE)
list(APPEND PICO_BOARD_HEADER_DIRS "${CMAKE_CURRENT_LIST_DIR}/bsp/boards")

# UART0 is the inter-CPU link on BOTH CPUs and must never carry stdio. The SDK
# would otherwise default stdio to UART and corrupt the link. Each app also
# calls fwog_configure_stdio(); this is the belt to that pair of braces.
set(PICO_STDIO_UART 0 CACHE BOOL "stdio over UART (forced off: UART0 is the link)" FORCE)

include(pico_sdk_import.cmake)
project(wilipodOG C CXX ASM)
set(CMAKE_C_STANDARD 11)
# genimage.py runs at build time to embed the display firmware.
find_package(Python3 COMPONENTS Interpreter REQUIRED)

pico_sdk_init()

add_subdirectory(bsp)

# Version string for the bootloader banner and for the display image the
# main CPU embeds. Evaluated at CONFIGURE time -- which is fine, because
# `fw build` configures on every invocation.
#
# Deliberately NOT compiled into display applications: their bytes must not
# change just because the git description did, or every commit would
# perturb the image CRC32 and force a reflash with no code change.
execute_process(
    COMMAND git describe --always --dirty
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    OUTPUT_VARIABLE FWOG_GIT_DESCRIBE
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    RESULT_VARIABLE _fwog_git_rc)
if(NOT _fwog_git_rc EQUAL 0 OR FWOG_GIT_DESCRIBE STREQUAL "")
    set(FWOG_GIT_DESCRIBE "dev")   # building outside a repository
endif()
message(STATUS "fwog version: ${FWOG_GIT_DESCRIBE}")

# The git COMMIT time, for the UF2 info record's build_ts. Deliberately NOT
# the wall clock: a configure-time timestamp would make two builds of
# identical source produce different bytes, for no information gained.
#
# Like FWOG_GIT_DESCRIBE above, this never reaches a display APPLICATION --
# see fwog_add_uf2_info() in bsp/CMakeLists.txt.
execute_process(
    COMMAND git log -1 --format=%ct
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    OUTPUT_VARIABLE FWOG_GIT_COMMIT_TS
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    RESULT_VARIABLE _fwog_ts_rc)
if(NOT _fwog_ts_rc EQUAL 0 OR NOT FWOG_GIT_COMMIT_TS MATCHES "^[0-9]+$")
    set(FWOG_GIT_COMMIT_TS 0)   # building outside a repository
endif()

# The app offset appears as a literal in three places: app_meta.h,
# fwog_display_app()'s linker region, and the UF2 the bootloader jumps into.
# app_meta.h is the source of truth; this parses it so a change there breaks
# the build here instead of producing display apps the bootloader cannot run.
file(READ ${CMAKE_CURRENT_LIST_DIR}/bsp/common/app_meta.h _fwog_meta_h)
string(REGEX MATCH "#define FWOG_APP_OFFSET[ \t]+(0x[0-9A-Fa-f]+)u"
       _m "${_fwog_meta_h}")
if(NOT CMAKE_MATCH_1 STREQUAL "0x21000")
    message(FATAL_ERROR
        "FWOG_APP_OFFSET is ${CMAKE_MATCH_1} in bsp/common/app_meta.h but "
        "fwog_display_app() links at 0x10021000. Update bsp/CMakeLists.txt.")
endif()

# Trimmed from the wiliOGbsp monorepo's own top-level CMakeLists.txt: that
# file adds a folder per OTHER app there, plus apps/lcd so that display-only
# apps can be paired with any main app via -DFWOG_DISPLAY_FIRMWARE=<name>.
# WiliPod pairs its own display and main halves in
# apps/wilipod/CMakeLists.txt (display declared first, so
# fwog_embed_display_image() always finds it), so none of that override
# machinery is needed for it -- this is the one real app this repo builds.
#
# apps/bl IS carried over, even though it has no main-CPU companion and
# nothing here uses -DFWOG_DISPLAY_FIRMWARE with it: `fw bootloader` (see
# README) builds and flashes it directly, and that is the one-time step a
# board needs before it can run wilipod_main (or anything else) at all.
add_subdirectory(apps/bl)
add_subdirectory(apps/wilipod)
