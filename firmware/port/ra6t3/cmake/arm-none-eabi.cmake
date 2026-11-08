# CMake toolchain file for the RA6T3 (Cortex-M33, single precision FPU) with GNU Arm Embedded.
# Point ARM_TOOLCHAIN_DIR at the bin/ folder of an arm-none-eabi GCC 12-14 installation, or have it in PATH.
#   cmake -S firmware/port/ra6t3 -B build/ra6t3 -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
#         -DARM_TOOLCHAIN_DIR="C:/Users/<you>/.mcuxpressotools/arm-gnu-toolchain-14.2.rel1-mingw-w64-x86_64-arm-none-eabi/bin"

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

if(DEFINED ARM_TOOLCHAIN_DIR)
    set(_tc_prefix "${ARM_TOOLCHAIN_DIR}/")
else()
    set(_tc_prefix "")
endif()

if(WIN32)
    set(_exe ".exe")
else()
    set(_exe "")
endif()

set(CMAKE_C_COMPILER   "${_tc_prefix}arm-none-eabi-gcc${_exe}")
set(CMAKE_CXX_COMPILER "${_tc_prefix}arm-none-eabi-g++${_exe}")
set(CMAKE_ASM_COMPILER "${_tc_prefix}arm-none-eabi-gcc${_exe}")
set(CMAKE_OBJCOPY      "${_tc_prefix}arm-none-eabi-objcopy${_exe}")
set(CMAKE_SIZE         "${_tc_prefix}arm-none-eabi-size${_exe}")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(AG_MCU_FLAGS "-mcpu=cortex-m33 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16")
set(CMAKE_C_FLAGS_INIT   "${AG_MCU_FLAGS} -ffunction-sections -fdata-sections -fno-strict-aliasing -Wall")
set(CMAKE_ASM_FLAGS_INIT "${AG_MCU_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${AG_MCU_FLAGS} --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
