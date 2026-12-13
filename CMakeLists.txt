cmake_minimum_required(VERSION 3.16)

project(msqto NONE)

option(BUILD_FC "Build Flight Controller firmware" OFF)
option(BUILD_COPROC "Build Coprocessor firmware" OFF)
option(BUILD_ALL "Build all firmware" OFF)

if(BUILD_ALL)
    set(BUILD_FC ON)
    set(BUILD_COPROC ON)
endif()

if(BUILD_FC)
    message(STATUS "Building Flight Controller firmware...")

    execute_process(
        COMMAND bash -c "
            set -e

            if [ ! -d betaflight/.git ]; then
                git clone --recurse-submodules https://github.com/betaflight/betaflight.git
            fi

            cp -aT betaflight_config/ betaflight/

            cd betaflight

            mkdir -p mk

            if ! grep -q '^GCC_REQUIRED_VERSION' mk/local.mk 2>/dev/null; then
                echo 'GCC_REQUIRED_VERSION = 14.3.1' >> mk/local.mk
            fi

            make CONFIG=MSQTO

            mkdir -p ../bin

            HEX_FILE=$(find obj -type f -name '*.hex' -print -quit)

            if [ -z \"$HEX_FILE\" ]; then
                echo 'ERROR: No HEX file found in obj/'
                exit 1
            fi

            cp \"$HEX_FILE\" ../bin/
        "
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/firmware
        RESULT_VARIABLE FC_RESULT
    )

    if(NOT FC_RESULT EQUAL 0)
        message(FATAL_ERROR "Flight Controller preparation failed")
    endif()
endif()

if(BUILD_COPROC)
    message(STATUS "Building Coprocessor firmware...")

    execute_process(
        COMMAND bash -c "
        "
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/firmware
        RESULT_VARIABLE COPROC_RESULT
    )

    if(NOT COPROC_RESULT EQUAL 0)
        message(FATAL_ERROR "Coprocessor command failed")
    endif()
endif()
