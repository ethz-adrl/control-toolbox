cmake_minimum_required(VERSION 3.20...3.31)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(CT_CORE_IS_TOP_LEVEL TRUE)
else()
  set(CT_CORE_IS_TOP_LEVEL FALSE)
endif()

if(NOT COMMAND ct_configure_explicit_templates)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/compilerSettings.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/explicitTemplateHelpers.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/ct-cmake-helpers.cmake)
  if(CT_CORE_IS_TOP_LEVEL)
    include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/clang-cxx-dev-tools.cmake)
  endif()
endif()

project(ct_core VERSION 4.0.0 LANGUAGES CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

option(CT_ENABLE_CPPAD "Enable CppAD auto-differentiation when found" ON)
option(CT_ENABLE_CPPADCG "Enable CppADCodeGen when found" ON)
option(CT_ENABLE_LLVM "Enable LLVM/Clang JIT when found" OFF)

set(ct_core_COMPILE_DEFINITIONS "")
set(ct_core_OPTIONAL_INCLUDE_DIRS "")
set(ct_core_OPTIONAL_LIBS "")

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

if(CT_ENABLE_LLVM)
  find_package(LLVM QUIET)
  find_package(Clang QUIET)
  if(LLVM_FOUND AND CLANG_FOUND)
    message(STATUS "Found LLVM/Clang ${LLVM_VERSION_MAJOR}.${LLVM_VERSION_MINOR}")
    set(LLVM ON)
    list(APPEND ct_core_COMPILE_DEFINITIONS
      LLVM_VERSION_MAJOR=${LLVM_VERSION_MAJOR}
      LLVM_VERSION_MINOR=${LLVM_VERSION_MINOR}
    )
    list(APPEND ct_core_OPTIONAL_LIBS ${CLANG_LIBS} ${LLVM_MODULE_LIBS})
    list(APPEND ct_core_OPTIONAL_INCLUDE_DIRS
      ${LLVM_INCLUDE_DIRS}
      ${CLANG_INCLUDE_DIRS}
    )
  else()
    message(STATUS "Could not find LLVM/Clang; LLVM-JIT disabled")
  endif()
endif()

if(CT_ENABLE_CPPAD)
  find_package(CppAD QUIET)
  if(CPPAD_FOUND)
    set(CPPAD ON)
    list(APPEND ct_core_COMPILE_DEFINITIONS CPPAD)
    list(APPEND ct_core_OPTIONAL_INCLUDE_DIRS ${CPPAD_INCLUDE_DIRS})
  else()
    message(STATUS "Could not find CppAD; auto-diff disabled")
  endif()
endif()

if(CT_ENABLE_CPPADCG)
  find_package(CppADCG QUIET)
  if(CPPADCG_FOUND)
    set(CPPADCG ON)
    list(APPEND ct_core_COMPILE_DEFINITIONS CPPADCG)
    list(APPEND ct_core_OPTIONAL_INCLUDE_DIRS ${CPPADCG_INCLUDE_DIRS})
  else()
    message(STATUS "Could not find CppADCodeGen; derivative codegen disabled")
  endif()
endif()

# Generate templateDir.h into the build tree to keep source tree clean.
set(CODEGEN_TEMPLATE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/templates")
set(CODEGEN_OUTPUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/generated")
set(ct_core_GENERATED_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_include")
file(MAKE_DIRECTORY "${ct_core_GENERATED_INCLUDE_DIR}/ct/core")
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/include/ct/core/templateDir.h.in
  ${ct_core_GENERATED_INCLUDE_DIR}/ct/core/templateDir.h
)

set(ct_core_TARGET_INCLUDE_DIRS
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${ct_core_GENERATED_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include>
  ${ct_core_OPTIONAL_INCLUDE_DIRS}
)

set(PRESPEC_LIB_NAMES "")
if(USE_PRESPEC)
  ct_configure_explicit_templates(
    "${CMAKE_CURRENT_SOURCE_DIR}/../ct/config/explicit_templates.cfg"
    "${CMAKE_CURRENT_SOURCE_DIR}/prespec/"
    "ct_core"
  )
  message(STATUS "CT Core explicit template libraries: ${PRESPEC_LIB_NAMES}")
  foreach(lib_name IN LISTS PRESPEC_LIB_NAMES)
    add_library(${lib_name} SHARED ${${lib_name}_SRCS})
    target_compile_features(${lib_name} PUBLIC cxx_std_20)
    target_include_directories(${lib_name} PUBLIC ${ct_core_TARGET_INCLUDE_DIRS})
    target_compile_definitions(${lib_name} PUBLIC ${ct_core_COMPILE_DEFINITIONS})
    target_link_libraries(${lib_name} PUBLIC
      Eigen3::Eigen
      Threads::Threads
      ${CMAKE_DL_LIBS}
      ${ct_core_OPTIONAL_LIBS}
    )
    if(TARGET Boost::headers)
      target_link_libraries(${lib_name} PUBLIC Boost::headers)
    elseif(TARGET Boost::boost)
      target_link_libraries(${lib_name} PUBLIC Boost::boost)
    else()
      target_include_directories(${lib_name} PUBLIC ${Boost_INCLUDE_DIRS})
    endif()
    ct_apply_internal_compile_options(${lib_name})
  endforeach()
endif()

add_library(ct_core INTERFACE)
add_library(ct::core ALIAS ct_core)
set_target_properties(ct_core PROPERTIES EXPORT_NAME core)

target_compile_features(ct_core INTERFACE cxx_std_20)
target_include_directories(ct_core INTERFACE ${ct_core_TARGET_INCLUDE_DIRS})
target_compile_definitions(ct_core INTERFACE ${ct_core_COMPILE_DEFINITIONS})
target_link_libraries(ct_core INTERFACE
  Eigen3::Eigen
  Threads::Threads
  ${CMAKE_DL_LIBS}
  ${ct_core_OPTIONAL_LIBS}
  ${PRESPEC_LIB_NAMES}
)
if(TARGET Boost::headers)
  target_link_libraries(ct_core INTERFACE Boost::headers)
elseif(TARGET Boost::boost)
  target_link_libraries(ct_core INTERFACE Boost::boost)
else()
  target_include_directories(ct_core INTERFACE ${Boost_INCLUDE_DIRS})
endif()

set(ct_core ct::core CACHE INTERNAL "ct_core library target.")
set(ct_core_EXAMPLES_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/examples/include"
  CACHE INTERNAL "ct_core examples header directory.")

if(BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

if(BUILD_TESTS)
  find_package(GTest REQUIRED)
  enable_testing()
  add_subdirectory(test)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(DIRECTORY include/ct/core DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ct)
install(FILES "${ct_core_GENERATED_INCLUDE_DIR}/ct/core/templateDir.h"
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ct/core)

install(
  TARGETS ct_core ${PRESPEC_LIB_NAMES}
  EXPORT ct_core_export
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(EXPORT ct_core_export
  FILE ct_coreTargets.cmake
  NAMESPACE ct::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_core
)

configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/ct_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/ct_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_core
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/ct_coreConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/ct_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/ct_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_core
)

if(CT_CORE_IS_TOP_LEVEL AND NOT TARGET uninstall)
  configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/cmake_uninstall.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
    IMMEDIATE @ONLY
  )
  add_custom_target(uninstall
    COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake
  )
endif()

if(CT_CORE_IS_TOP_LEVEL)
  add_subdirectory(doc)
endif()
