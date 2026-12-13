cmake_minimum_required(VERSION 3.16)

project(msqto NONE)

option(BUILD_FC "Build Flight Controller firmware" OFF)
option(BUILD_COPROC "Build Coprocessor firmware" OFF)

if(BUILD_FC)
    message(STATUS "Building Flight Controller firmware...")

    execute_process(
        COMMAND bash -c "
            cd firmware &&
            if [ ! -d betaflight ]; then
                git clone --recurse-submodules https://github.com/betaflight/betaflight.git
            fi &&
            cp -aT betaflight_config/ betaflight/ &&
            cd betaflight &&
            mkdir -p mk &&
            grep -q '^GCC_REQUIRED_VERSION' mk/local.mk 2>/dev/null ||
                echo 'GCC_REQUIRED_VERSION = 14.3.1' >> mk/local.mk
            make CONFIG=MSQTO
        "
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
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
            echo 'Running Coprocessor commands...'
        "
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        RESULT_VARIABLE COPROC_RESULT
    )

    if(NOT COPROC_RESULT EQUAL 0)
        message(FATAL_ERROR "Coprocessor command failed")
    endif()
endif()
