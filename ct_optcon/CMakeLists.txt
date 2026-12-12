cmake_minimum_required(VERSION 3.20...3.31)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(CT_OPTCON_IS_TOP_LEVEL TRUE)
else()
  set(CT_OPTCON_IS_TOP_LEVEL FALSE)
endif()

if(NOT COMMAND ct_configure_explicit_templates)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/compilerSettings.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/explicitTemplateHelpers.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/ct-cmake-helpers.cmake)
  if(CT_OPTCON_IS_TOP_LEVEL)
    include(${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/clang-cxx-dev-tools.cmake)
  endif()
endif()

project(ct_optcon VERSION 4.0.0 LANGUAGES CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

if(NOT TARGET ct::core)
  find_package(ct_core REQUIRED)
endif()
importInterfaceCompileDefinitionsAsOptions(ct_core)

option(MATLAB "Compile with MATLAB support" OFF)
option(MATLAB_FULL_LOG "Expose all variables to MATLAB" OFF)
option(DEBUG_PRINT "Print debug messages" OFF)
option(CT_ENABLE_HPIPM "Enable HPIPM/BLASFEO QP solver when found" ON)
option(CT_ENABLE_IPOPT "Enable IPOPT NLP solver when found" ON)

set(ct_optcon_COMPILE_DEFINITIONS "")
set(ct_optcon_OPTIONAL_INCLUDE_DIRS "")
set(ct_optcon_OPTIONAL_LIBS "")

if(DEBUG_PRINT)
  message(STATUS "Debug Print ON")
  list(APPEND ct_optcon_COMPILE_DEFINITIONS DEBUG_PRINT)
endif()

if(MATLAB_FULL_LOG)
  message(WARNING "Compiling with full log to MATLAB. Execution will be slow.")
  set(MATLAB ON)
  list(APPEND ct_optcon_COMPILE_DEFINITIONS MATLAB_FULL_LOG)
endif()

if(MATLAB)
  message(STATUS "MATLAB support ON")
  find_package(matlab_cpp_interface REQUIRED)
  list(APPEND ct_optcon_COMPILE_DEFINITIONS MATLAB)
  list(APPEND ct_optcon_OPTIONAL_INCLUDE_DIRS
    ${matlab_cpp_interface_INCLUDE_DIRS})
  list(APPEND ct_optcon_OPTIONAL_LIBS ${matlab_cpp_interface_LIBRARIES})
endif()

find_package(OpenMP QUIET COMPONENTS CXX)
if(OpenMP_CXX_FOUND)
  list(APPEND ct_optcon_OPTIONAL_LIBS OpenMP::OpenMP_CXX)
endif()

find_package(LAPACK QUIET)
set(LAPACK_LIBS "")
if(LAPACK_FOUND)
  message(STATUS "Found LAPACK library")
  if(TARGET LAPACK::LAPACK)
    set(LAPACK_LIBS LAPACK::LAPACK)
  else()
    set(LAPACK_LIBS lapack)
  endif()
  list(APPEND ct_optcon_COMPILE_DEFINITIONS CT_USE_LAPACK)
else()
  message(STATUS "Could not find LAPACK library")
endif()

list(APPEND CMAKE_PREFIX_PATH "/opt" "/opt/blasfeo" "/opt/hpipm")
set(HPIPM_LIBS "")
if(CT_ENABLE_HPIPM AND HPIPM)
  find_package(blasfeo QUIET)
  find_package(hpipm QUIET)
  if(blasfeo_FOUND AND hpipm_FOUND)
    message(STATUS "Found HPIPM and BLASFEO")
    set(HPIPM ON)
    list(APPEND HPIPM_LIBS hpipm blasfeo)
    list(APPEND ct_optcon_COMPILE_DEFINITIONS HPIPM)
  else()
    set(HPIPM OFF)
    message(WARNING "Could not find HPIPM or BLASFEO")
  endif()
else()
  set(HPIPM OFF)
endif()

set(IPOPT_LIBS "")
if(CT_ENABLE_IPOPT)
  find_package(IPOPT QUIET)
  if(IPOPT_FOUND)
    set(BUILD_WITH_IPOPT_SUPPORT ON)
    message(STATUS "Found IPOPT - building with IPOPT support")
    set(IPOPT_LIBS ${IPOPT_LIBRARIES})
    list(APPEND ct_optcon_OPTIONAL_INCLUDE_DIRS ${IPOPT_INCLUDE_DIRS})
    list(APPEND ct_optcon_COMPILE_DEFINITIONS
      BUILD_WITH_IPOPT_SUPPORT ${IPOPT_DEFINITIONS})
  endif()
endif()

set(ct_optcon_TARGET_INCLUDE_DIRS
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${ct_optcon_OPTIONAL_INCLUDE_DIRS}
)

set(PRESPEC_LIB_NAMES "")
if(USE_PRESPEC)
  ct_configure_explicit_templates(
    "${CMAKE_CURRENT_SOURCE_DIR}/../ct/config/explicit_templates.cfg"
    "${CMAKE_CURRENT_SOURCE_DIR}/prespec/"
    "ct_optcon"
  )
  message(STATUS "CT Optcon explicit template libraries: ${PRESPEC_LIB_NAMES}")
  foreach(lib_name IN LISTS PRESPEC_LIB_NAMES)
    add_library(${lib_name} SHARED ${${lib_name}_SRCS})
    target_include_directories(${lib_name} PUBLIC
      ${ct_optcon_TARGET_INCLUDE_DIRS})
    target_compile_definitions(${lib_name} PUBLIC
      ${ct_optcon_COMPILE_DEFINITIONS})
    target_link_libraries(${lib_name} PUBLIC
      ct::core
      ${ct_optcon_OPTIONAL_LIBS}
      ${LAPACK_LIBS}
      ${HPIPM_LIBS}
      ${IPOPT_LIBS}
    )
    ct_apply_internal_compile_options(${lib_name})
  endforeach()
endif()

add_library(ct_optcon INTERFACE)
add_library(ct::optcon ALIAS ct_optcon)
set_target_properties(ct_optcon PROPERTIES EXPORT_NAME optcon)

target_include_directories(ct_optcon INTERFACE ${ct_optcon_TARGET_INCLUDE_DIRS})
target_compile_definitions(ct_optcon INTERFACE ${ct_optcon_COMPILE_DEFINITIONS})
target_link_libraries(ct_optcon INTERFACE
  ct::core
  ${ct_optcon_OPTIONAL_LIBS}
  ${LAPACK_LIBS}
  ${HPIPM_LIBS}
  ${IPOPT_LIBS}
  ${PRESPEC_LIB_NAMES}
)

set(ct_optcon ct::optcon CACHE INTERNAL "ct_optcon library target.")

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

install(DIRECTORY include/ct/optcon DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ct)

install(
  TARGETS ct_optcon ${PRESPEC_LIB_NAMES}
  EXPORT ct_optcon_export
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(EXPORT ct_optcon_export
  FILE ct_optconTargets.cmake
  NAMESPACE ct::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_optcon
)

configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/ct_optconConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/ct_optconConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_optcon
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/ct_optconConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/ct_optconConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/ct_optconConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_optcon
)

if(CT_OPTCON_IS_TOP_LEVEL AND NOT TARGET uninstall)
  configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/../ct/cmake/cmake_uninstall.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
    IMMEDIATE @ONLY
  )
  add_custom_target(uninstall
    COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake
  )
endif()

if(CT_OPTCON_IS_TOP_LEVEL)
  add_subdirectory(doc)
endif()
