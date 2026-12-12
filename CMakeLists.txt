cmake_minimum_required(VERSION 3.20)

project(control_toolbox VERSION 3.0.2 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()

include(CTest)

list(APPEND CMAKE_PREFIX_PATH "/opt" "/opt/blasfeo" "/opt/hpipm")

include(${CMAKE_CURRENT_SOURCE_DIR}/ct/cmake/compilerSettings.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/ct/cmake/explicitTemplateHelpers.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/ct/cmake/clang-cxx-dev-tools.cmake)

add_subdirectory(ct_core)
add_subdirectory(ct_optcon)
