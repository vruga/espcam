cmake_minimum_required(VERSION 3.16)

# Pull in the ESP-IDF CMake build system.
# Make sure IDF_PATH is set (it is automatically when you run ". $IDF_PATH/export.sh").
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(fountain_codes)
