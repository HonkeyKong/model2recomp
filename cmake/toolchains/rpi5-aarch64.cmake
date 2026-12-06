# Cross-compile for a Raspberry Pi 5 (Cortex-A76, 64-bit Raspberry Pi OS)
# from an x86-64 Linux host, against a copy of the Pi's root filesystem.
#
#   cmake -S . -B build-rpi5 \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/rpi5-aarch64.cmake \
#         -DRPI_SYSROOT=/path/to/sysroot
#
# RPI_SYSROOT (or the environment variable of that name) is the sysroot; it
# needs libsdl2-dev installed on the Pi before it was copied.
#
# The compiler is clang with lld, not a distribution's aarch64-linux-gnu-gcc.
# Ubuntu's cross GCC searches its own glibc's headers and libraries ahead of
# the sysroot's, so a binary built with it on a newer host asks for a newer
# glibc than the Pi has (sqrtf@GLIBC_2.43 against Bookworm's 2.36) and will
# not start. Clang takes the headers, glibc, crt files and libgcc all from
# the sysroot.

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

if(NOT RPI_SYSROOT AND DEFINED ENV{RPI_SYSROOT})
    set(RPI_SYSROOT "$ENV{RPI_SYSROOT}")
endif()
if(NOT RPI_SYSROOT)
    message(FATAL_ERROR "Set RPI_SYSROOT to the Raspberry Pi sysroot")
endif()
set(RPI_SYSROOT "${RPI_SYSROOT}" CACHE PATH "Raspberry Pi sysroot")
# try_compile projects get a fresh cache; pass the sysroot on to them.
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES RPI_SYSROOT)

set(RPI_TARGET aarch64-linux-gnu)
set(CMAKE_C_COMPILER clang)
set(CMAKE_C_COMPILER_TARGET ${RPI_TARGET})
set(CMAKE_CXX_COMPILER clang++)
set(CMAKE_CXX_COMPILER_TARGET ${RPI_TARGET})

set(CMAKE_SYSROOT "${RPI_SYSROOT}")
set(CMAKE_FIND_ROOT_PATH "${RPI_SYSROOT}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# Tune for the Pi 5's cores; the binary still runs on any ARMv8.2-A.
set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-a76")

# Libraries SDL2 pulls in (libdrm, libwayland, ...) are resolved through the
# sysroot's multiarch directory at link time.
set(CMAKE_EXE_LINKER_FLAGS_INIT
    "-fuse-ld=lld -Wl,-rpath-link,${RPI_SYSROOT}/usr/lib/${RPI_TARGET}")
