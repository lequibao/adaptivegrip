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
# DRV8316 measured on the bench (2026-11-22): the output of the phase that sources current into the motor rises.
set(AG_CSA_POLARITY "1.0f" CACHE STRING "+1.0f if the amplifier output rises for current flowing into the motor (DRV8316), else -1.0f")
option(AG_SENSE_SWAP_VW "Current signal of phase V is on A2 and of phase W on A1" OFF)

# Drivers with one PWM input per phase (DRV8316 in 3x mode, SimpleFOCMini): only the high-side signals are routed.
option(AG_PWM_3X "BLDC driver takes three PWM signals; leave the low-side PWM pins unconfigured" OFF)

# Motor data set compiled into the defaults. "" = generic placeholders; "2804" = 2804 gimbal motor (7 pole pairs).
set(AG_MOTOR_PROFILE "" CACHE STRING "Motor profile for the defaults: empty or 2804")

# The mechanism behind the motor. Parameters set on the console are lost at reset, so a board that must work from
# its button alone after power-up needs them here. Either a plain ratio (also a "virtual reduction" that makes
# the closing move long enough on a bare motor, e.g. 150), or a jaw on a screw: millimetres of jaw travel per
# motor turn and the travel from fully open to fully closed. The screw takes precedence over the ratio.
set(AG_MECH_RATIO "" CACHE STRING "Motor turns per finger turn (empty = 1, direct drive)")
set(AG_SCREW_LEAD_MM "" CACHE STRING "Screw jaw: jaw travel per motor turn in mm (empty = no screw)")
set(AG_JAW_TRAVEL_MM "" CACHE STRING "Screw jaw: travel from fully open to fully closed in mm")
set(AG_SCREW_EFFICIENCY "" CACHE STRING "Screw jaw: efficiency 0..1 (empty = keep the default)")
# A named mechanism instead: "finger30" = the printed single finger in mechanism/finger (30:1 spur gears).
set(AG_MECHANISM "" CACHE STRING "Mechanism preset: empty, finger30 or vise1")
set(AG_MECH_CLOSING_DIR "" CACHE STRING "+1 or -1: motor direction that closes (empty = +1)")

# Reference shaft encoder for validating the sensorless estimates (never used for control).
option(AG_ENCODER_AS5600 "Read an AS5600 over I2C on the Arduino SDA/SCL pins (P101/P100) as ground truth" OFF)
# Incremental A/B encoder on the same two pins (A = P101, B = P100), decoded by GPT5. Value = edge counts per
# mechanical revolution (4 x lines); 0 = not fitted. Takes precedence over AG_ENCODER_AS5600.
set(AG_ENCODER_QUAD_CPR "0" CACHE STRING "Quadrature reference encoder: counts per revolution (0 = none)")

# One switch for the bench set-up of 2026-11: SimpleFOCMini v2 (DRV8316, 3x PWM, 150 mV/A, VCC/11) + 2804 motor.
option(AG_BOARD_SIMPLEFOC_MINI_V2 "Preset: BLDC on a SimpleFOCMini v2 with the 2804 gimbal motor" OFF)
if(AG_BOARD_SIMPLEFOC_MINI_V2)
    set(AG_DEFAULT_MOTOR_TYPE 1)
    set(AG_SENSE_EXTERNAL_CSA ON)
    set(AG_PWM_3X ON)
    # The encoder on the bench motor drives A/B quadrature on its "SDA/SCL" pins (found 2026-11-22).
    if(AG_ENCODER_QUAD_CPR STREQUAL "0")
        set(AG_ENCODER_QUAD_CPR "4096")
    endif()
    set(AG_CSA_V_PER_A "0.15f")
    set(AG_VBUS_DIVIDER_RATIO "11.0f")
    if(AG_MOTOR_PROFILE STREQUAL "")
        set(AG_MOTOR_PROFILE "2804")
    endif()
endif()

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
if(AG_PWM_3X)
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_PWM_3X=1)
endif()
if(NOT AG_ENCODER_QUAD_CPR STREQUAL "0")
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_ENCODER_QUAD_CPR=${AG_ENCODER_QUAD_CPR})
elseif(AG_ENCODER_AS5600)
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_ENCODER_AS5600=1)
endif()
if(AG_SENSE_SWAP_VW)
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_SENSE_SWAP_VW=1)
endif()
if(AG_MOTOR_PROFILE STREQUAL "2804")
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_CFG_MOTOR_PROFILE_2804=1)
elseif(NOT AG_MOTOR_PROFILE STREQUAL "")
    message(FATAL_ERROR "Unknown AG_MOTOR_PROFILE '${AG_MOTOR_PROFILE}' (known: 2804)")
endif()
if(AG_MECHANISM STREQUAL "finger30")
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_CFG_MECH_FINGER30=1)
elseif(AG_MECHANISM STREQUAL "vise1")
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_CFG_MECH_VISE1=1)
elseif(NOT AG_MECHANISM STREQUAL "")
    message(FATAL_ERROR "Unknown AG_MECHANISM '${AG_MECHANISM}' (known: finger30, vise1)")
endif()
if(NOT AG_MECH_CLOSING_DIR STREQUAL "")
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_CFG_MECH_CLOSING_DIR=${AG_MECH_CLOSING_DIR})
endif()
if(NOT AG_MECH_RATIO STREQUAL "")
    target_compile_definitions(adaptivegrip.elf PRIVATE AG_CFG_MECH_RATIO=${AG_MECH_RATIO})
endif()
if(NOT AG_SCREW_LEAD_MM STREQUAL "")
    if(AG_JAW_TRAVEL_MM STREQUAL "")
        message(FATAL_ERROR "AG_SCREW_LEAD_MM needs AG_JAW_TRAVEL_MM as well")
    endif()
    target_compile_definitions(adaptivegrip.elf PRIVATE
        AG_CFG_SCREW_LEAD_MM=${AG_SCREW_LEAD_MM}
        AG_CFG_JAW_TRAVEL_MM=${AG_JAW_TRAVEL_MM})
    if(NOT AG_SCREW_EFFICIENCY STREQUAL "")
        target_compile_definitions(adaptivegrip.elf PRIVATE AG_CFG_SCREW_EFFICIENCY=${AG_SCREW_EFFICIENCY})
    endif()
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
