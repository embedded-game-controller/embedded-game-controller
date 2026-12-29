cmake_minimum_required(VERSION 3.13)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")

set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

set(EGC_MAJOR 0)
set(EGC_MINOR 1)
set(EGC_PATCH 0)
execute_process(COMMAND
    git describe --dirty --always --exclude "*"
    OUTPUT_VARIABLE EGC_HASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
)

project(
    embedded-game-controller
    VERSION ${EGC_MAJOR}.${EGC_MINOR}.${EGC_PATCH}
    LANGUAGES ASM C CXX
)

include(CMakeDependentOption)

if(NINTENDO_GAMECUBE OR NINTENDO_WII)
    set(WITH_DRIVER_GAMECUBE_DEFAULT ON)
else()
    set(WITH_DRIVER_GAMECUBE_DEFAULT OFF)
endif()

option(WITH_BLUETOOTH "Support bluetooth controllers" ON)
option(WITH_DEBUG "Print debug messages" OFF)
option(BUILD_EXAMPLE "Build example program" OFF)
option(BUILD_TESTS "Build and run tests" OFF)
option(ENABLE_COVERAGE "Enable code coverage rules" OFF)

option(WITH_DRIVER_DS3 "Enable DualShock 3 driver" ON)
option(WITH_DRIVER_DS4 "Enable DualShock 4 driver" ON)
option(WITH_DRIVER_GAMECUBE "Enable GameCube driver" ${WITH_DRIVER_GAMECUBE_DEFAULT})
option(WITH_DRIVER_NINTENDO_SWITCH "Enable Nintendo Switch driver" ON)
option(WITH_DRIVER_GENERIC "Enable generic driver" ON)
option(WITH_GENERIC_MAPPINGS "Enable hardcoded generic mappings" ON)
cmake_dependent_option(WITH_DRIVER_WIIMOTE "Enable Wii remote driver" ON
                       "WITH_BLUETOOTH" OFF)

include(GNUInstallDirs)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# This is a hack just to provide a more readable name to our target platform.
# We could try to add a cmake toolchain file for Starlet in devkitPro.
if(CMAKE_SYSTEM_NAME MATCHES "Generic-dkP")
    set(CMAKE_SYSTEM_NAME "Starlet")
endif()

if(CMAKE_SYSTEM_NAME MATCHES "Starlet")
    set(ARCH -mcpu=arm926ej-s -mthumb -mthumb-interwork -mbig-endian)
    set(EXTRA_CFLAGS -fno-builtin -ffreestanding)
    set(EXTRA_LDFLAGS -nostdlib)
    set(EXTRA_LIBS cios-lib)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)

add_compile_options(
    ${ARCH}
    ${EXTRA_CFLAGS}
    -Wall
)

if((NOT NINTENDO_GAMECUBE) AND (NOT NINTENDO_WII))
    add_compile_options(
        -fomit-frame-pointer
        -ffunction-sections
    )
endif()

if(BUILD_TESTS AND ENABLE_COVERAGE)
    include(CodeCoverage)
    append_coverage_compiler_flags()
endif()

add_subdirectory(embedded-game-controller)

if(CMAKE_SYSTEM_NAME MATCHES "Starlet")
    add_subdirectory(cios-lib)
endif()

if(BUILD_EXAMPLE)
    add_subdirectory(example)
endif()

if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
