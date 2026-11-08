cmake_minimum_required(VERSION 3.20)

# AdaptiveGrip - RA6T3 motor-sensed adaptive gripper.
#
# Two build flavours share firmware/src (the portable core):
#   * Host (default when not cross compiling): core + host simulator HAL + unit/integration tests.
#   * Target: firmware/port/ra6t3/CMakeLists.txt, configured with the arm-none-eabi toolchain file
#     cmake/arm-none-eabi.cmake (see docs/bringup.md).

project(adaptivegrip C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(AG_MOTOR_BLDC "Build for the 3-phase BLDC path instead of the bipolar stepper" OFF)
set(AG_VBUS_DIVIDER_RATIO "0.0f" CACHE STRING "Bus-voltage divider ratio (0 = none wired)")

if(AG_MOTOR_BLDC)
    set(AG_DEFAULT_MOTOR_TYPE 1)
else()
    set(AG_DEFAULT_MOTOR_TYPE 0)
endif()

file(GLOB_RECURSE AG_CORE_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/firmware/src/*.c)

add_library(ag_core STATIC ${AG_CORE_SOURCES})
target_include_directories(ag_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/firmware/src)
target_compile_definitions(ag_core PUBLIC
    AG_DEFAULT_MOTOR_TYPE=${AG_DEFAULT_MOTOR_TYPE}
    AG_VBUS_DIVIDER_RATIO=${AG_VBUS_DIVIDER_RATIO})

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ag_core PRIVATE -Wall -Wextra -Wshadow -Wundef -Wconversion -Wno-sign-conversion
        -Wdouble-promotion -Wno-unused-parameter)
endif()

if(NOT CMAKE_CROSSCOMPILING)
    # ---------------------------------------------------------------- host simulator + tests
    add_library(ag_host STATIC
        firmware/port/host/hal_host.c
        firmware/port/host/sim_motor.c)
    target_include_directories(ag_host PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/firmware/port/host)
    target_link_libraries(ag_host PUBLIC ag_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(ag_host PRIVATE -Wall -Wextra)
    endif()

    enable_testing()
    file(GLOB AG_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/*.c)
    add_executable(ag_tests ${AG_TEST_SOURCES})
    target_include_directories(ag_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_link_libraries(ag_tests PRIVATE ag_host ag_core m)
    add_test(NAME ag_tests COMMAND ag_tests)

    # Simulation runner: scripted gripper cycle printing telemetry CSV (tools/plot_telemetry.py reads it).
    add_executable(ag_sim tools/sim_main.c)
    target_link_libraries(ag_sim PRIVATE ag_host ag_core m)
endif()
