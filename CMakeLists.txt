cmake_minimum_required(VERSION 3.16)

# Firmware version shown in the web UI / /api/status: short git hash (+ "-dirty").
execute_process(
    COMMAND git rev-parse --short=7 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    OUTPUT_VARIABLE BRIDGE_GIT_HASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
execute_process(
    COMMAND git status --porcelain --untracked-files=no
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    OUTPUT_VARIABLE BRIDGE_GIT_DIRTY
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(BRIDGE_GIT_HASH)
    set(PROJECT_VER "${BRIDGE_GIT_HASH}")
    if(BRIDGE_GIT_DIRTY)
        set(PROJECT_VER "${BRIDGE_GIT_HASH}-dirty")
    endif()
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(honda_victron_bridge)
