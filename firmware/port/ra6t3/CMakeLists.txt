cmake_minimum_required(VERSION 3.20)

# AdaptiveGrip firmware for the Renesas FPB-RA6T3 (R7FA6T3BB3CFM), FSP 5.4.0 sources, GNU Arm Embedded.
#
#   python tools/fetch_fsp.py                      # once: populates firmware/port/ra6t3/ra and script/fsp.ld
#   cmake -S firmware/port/ra6t3 -B build/ra6t3 -G Ninja -DCMAKE_BUILD_TYPE=Debug \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DARM_TOOLCHAIN_DIR=<path to arm-none-eabi bin>
#   cmake --build build/ra6t3
#
# Select the motor path with -DAG_MOTOR_BLDC=ON (default: bipolar stepper on two H-bridges).

project(adaptivegrip_ra6t3 C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)   # FSP uses GNU extensions

option(AG_MOTOR_BLDC "Build for the 3-phase BLDC path instead of the bipolar stepper" OFF)
set(AG_VBUS_DIVIDER_RATIO "0.0f" CACHE STRING "Bus-voltage divider ratio on AN004 (0 = none wired)")
if(AG_MOTOR_BLDC)
    set(AG_DEFAULT_MOTOR_TYPE 1)
else()
    set(AG_DEFAULT_MOTOR_TYPE 0)
endif()

# Current sensing source. OFF: 100 mOhm shunts straight into the RA6T3 PGA (pseudo-differential, gain 2.333).
# ON: the driver supplies amplified signals itself (DRV8316 SOA/SOB/SOC on A0/A1/A2); the PGA is bypassed.
option(AG_SENSE_EXTERNAL_CSA "Phase currents come from the driver's own amplifier outputs; bypass the internal PGA" OFF)
set(AG_CSA_V_PER_A "0.15f" CACHE STRING "External amplifier gain at the ADC pin in V/A (DRV8316: 0.15, 0.3, 0.6 or 1.2)")
set(AG_CSA_POLARITY "-1.0f" CACHE STRING "+1.0f if the amplifier output rises for current flowing into the motor, else -1.0f (verify on the bench)")

set(PORT ${CMAKE_CURRENT_SOURCE_DIR})
set(CORE ${PORT}/../../src)
set(RA   ${PORT}/ra)

if(NOT EXISTS ${RA}/fsp/src/bsp/mcu/all/bsp_common.c)
    message(FATAL_ERROR "FSP sources not found in ${RA}. Run: python tools/fetch_fsp.py")
endif()

file(GLOB_RECURSE FSP_SOURCES CONFIGURE_DEPENDS ${RA}/fsp/src/*.c ${RA}/board/*.c)
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS ${CORE}/*.c)
file(GLOB PORT_SOURCES CONFIGURE_DEPENDS ${PORT}/src/*.c ${PORT}/ra_gen/*.c)

add_executable(adaptivegrip.elf ${FSP_SOURCES} ${CORE_SOURCES} ${PORT_SOURCES})

target_include_directories(adaptivegrip.elf PRIVATE
    ${RA}/arm/CMSIS_6/CMSIS/Core/Include
    ${RA}/fsp/inc
    ${RA}/fsp/inc/api
    ${RA}/fsp/inc/instances
    ${RA}/fsp/src/bsp/mcu/all
    ${RA}/fsp/src/bsp/mcu/ra6t3
    ${RA}/fsp/src/bsp/cmsis/Device/RENESAS/Include
    ${RA}/board/ra6t3_fpb
    ${PORT}/ra_gen
    ${PORT}/ra_cfg/fsp_cfg
    ${PORT}/ra_cfg/fsp_cfg/bsp
    ${PORT}/src
    ${CORE})

target_compile_definitions(adaptivegrip.elf PRIVATE
    _RENESAS_RA_
    _RA_CORE=CM33
    _RA_ORDINAL=1
    AG_TARGET_RA6T3
    AG_DEFAULT_MOTOR_TYPE=${AG_DEFAULT_MOTOR_TYPE}
    AG_VBUS_DIVIDER_RATIO=${AG_VBUS_DIVIDER_RATIO})

if(AG_SENSE_EXTERNAL_CSA)
    target_compile_definitions(adaptivegrip.elf PRIVATE
        AG_SENSE_EXTERNAL_CSA=1
        AG_CFG_CSA_V_PER_A=${AG_CSA_V_PER_A}
        AG_CFG_SENSE_POLARITY=${AG_CSA_POLARITY})
endif()

target_compile_options(adaptivegrip.elf PRIVATE
    -Wall -Wno-unused-parameter
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g>)

target_link_options(adaptivegrip.elf PRIVATE
    -T${PORT}/script/fsp.ld
    -L${PORT}/script
    -Wl,-Map=${CMAKE_BINARY_DIR}/adaptivegrip.map
    -Wl,--print-memory-usage)

# Intel HEX only: a raw binary would span from code flash to the option-setting memory at 0x0100A100.
add_custom_command(TARGET adaptivegrip.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:adaptivegrip.elf> ${CMAKE_BINARY_DIR}/adaptivegrip.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:adaptivegrip.elf>
    COMMENT "Generating hex")
