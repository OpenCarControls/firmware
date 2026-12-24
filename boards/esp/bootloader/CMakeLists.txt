# The second-stage bootloader only: see README.md. The app here is never flashed.
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(COMPONENTS main)
project(open_car_bootloader)
