cmake_minimum_required(VERSION 3.20...3.31)

project(control_toolbox VERSION 4.0.0 LANGUAGES CXX C)

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(CT_IS_TOP_LEVEL TRUE)
else()
  set(CT_IS_TOP_LEVEL FALSE)
endif()

if(CT_IS_TOP_LEVEL)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
  endif()
  if(NOT DEFINED CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
  endif()
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

option(BUILD_TESTS "Build Control Toolbox unit tests" ${CT_IS_TOP_LEVEL})
option(CT_ENABLE_CPPAD "Enable CppAD auto-differentiation when found" ON)
option(CT_ENABLE_CPPADCG "Enable CppADCodeGen when found" ON)
option(CT_ENABLE_LLVM "Enable LLVM/Clang JIT when found" OFF)
option(CT_ENABLE_HPIPM "Enable HPIPM/BLASFEO QP solver when found" ON)
option(CT_ENABLE_IPOPT "Enable IPOPT NLP solver when found" ON)
option(CT_ENABLE_PINOCCHIO "Enable optional Pinocchio rigid-body bridge when found" ON)

if(APPLE)
  set(CMAKE_MACOSX_RPATH ON)
  set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
  list(APPEND CMAKE_PREFIX_PATH
    "/opt/homebrew/opt/eigen@3"
    "/usr/local/opt/eigen@3"
    "/opt/homebrew"
    "/usr/local"
  )
endif()
list(APPEND CMAKE_PREFIX_PATH "/opt" "/opt/blasfeo" "/opt/hpipm" "/opt/pinocchio" "/opt/mujoco")

include(${CMAKE_CURRENT_SOURCE_DIR}/ct/cmake/compilerSettings.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/ct/cmake/ct-cmake-helpers.cmake)
if(CT_IS_TOP_LEVEL)
  include(CTest)
  include(${CMAKE_CURRENT_SOURCE_DIR}/ct/cmake/clang-cxx-dev-tools.cmake)
endif()

option(CT_BUILD_MODELS "Build ct_models asset library" ON)
add_subdirectory(ct)
if(CT_BUILD_MODELS)
  add_subdirectory(ct_models)
  if(CT_BUILD_EXAMPLES)
    include(${CMAKE_CURRENT_SOURCE_DIR}/ct/examples/zero_to_mpc.cmake)
  endif()
endif()

if(CT_IS_TOP_LEVEL)
  include(GNUInstallDirs)
  include(CMakePackageConfigHelpers)

  configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/control_toolboxConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/control_toolboxConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/control_toolbox
  )
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/control_toolboxConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
  )
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/control_toolboxConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/control_toolboxConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/control_toolbox
  )
endif()
