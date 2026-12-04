cmake_minimum_required(VERSION 3.16)

project(OneWheelIntelliSense LANGUAGES C)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

file(GLOB_RECURSE ONEWHEEL_C_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/code/*.c"
)

file(GLOB_RECURSE ONEWHEEL_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/code/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/libraries/*.h"
    "${CMAKE_CURRENT_SOURCE_DIR}/user/*.h"
)

set(ONEWHEEL_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}"
)

foreach(header IN LISTS ONEWHEEL_HEADERS)
    get_filename_component(header_dir "${header}" DIRECTORY)
    list(APPEND ONEWHEEL_INCLUDE_DIRS "${header_dir}")
endforeach()
list(REMOVE_DUPLICATES ONEWHEEL_INCLUDE_DIRS)

# This target supplies the source and include paths for editor IntelliSense.
# Build the firmware with the TASKING toolchain in AURIX Development Studio.
add_library(OneWheelIntelliSense OBJECT EXCLUDE_FROM_ALL ${ONEWHEEL_C_SOURCES})
target_include_directories(OneWheelIntelliSense PRIVATE ${ONEWHEEL_INCLUDE_DIRS})
set_target_properties(OneWheelIntelliSense PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS YES
)
