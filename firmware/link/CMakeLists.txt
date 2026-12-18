cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../common" "${CMAKE_CURRENT_LIST_DIR}/../radio")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(hand_drone_link)
