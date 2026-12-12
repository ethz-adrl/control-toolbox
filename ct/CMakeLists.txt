cmake_minimum_required(VERSION 3.20...3.31)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(CT_LIB_IS_TOP_LEVEL TRUE)
else()
  set(CT_LIB_IS_TOP_LEVEL FALSE)
endif()

project(ct VERSION 4.0.0 LANGUAGES CXX)

if(CT_LIB_IS_TOP_LEVEL)
  if(NOT DEFINED CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
  endif()
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(NOT COMMAND ct_apply_internal_compile_options)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/compilerSettings.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/ct-cmake-helpers.cmake)
endif()

option(BUILD_TESTS "Build Control Toolbox unit tests" ${CT_LIB_IS_TOP_LEVEL})
option(CT_ENABLE_HPIPM "Enable HPIPM/BLASFEO QP solver when found" ON)

find_package(Eigen3 REQUIRED)

list(APPEND CMAKE_PREFIX_PATH "/opt" "/opt/blasfeo" "/opt/hpipm")
set(CT_HAVE_HPIPM FALSE)
set(CT_HPIPM_LIBS "")
if(CT_ENABLE_HPIPM)
  find_package(blasfeo QUIET)
  find_package(hpipm QUIET)
  if(blasfeo_FOUND AND hpipm_FOUND)
    set(CT_HAVE_HPIPM TRUE)
    set(CT_HPIPM_LIBS hpipm blasfeo)
    message(STATUS "ct::ct enabled with HPIPM + BLASFEO")
  else()
    message(STATUS "ct::ct building without HPIPM (Riccati backend only)")
  endif()
endif()

set(CT_SOURCES
  src/control.cpp
  src/dynamics.cpp
  src/filter.cpp
  src/ilqr.cpp
  src/lqoc.cpp
  src/lqr.cpp
  src/mpc.cpp
)

add_library(ct ${CT_SOURCES})
add_library(ct::ct ALIAS ct)

set_target_properties(ct PROPERTIES
  EXPORT_NAME ct
  POSITION_INDEPENDENT_CODE ON
)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

target_compile_features(ct PUBLIC cxx_std_20)
target_include_directories(ct PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(ct PUBLIC Eigen3::Eigen)
if(CT_HAVE_HPIPM)
  target_compile_definitions(ct PRIVATE CT_USE_HPIPM)
  target_link_libraries(ct PRIVATE ${CT_HPIPM_LIBS})
endif()
ct_apply_internal_compile_options(ct)

install(DIRECTORY include/ct
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(TARGETS ct
  EXPORT ct_export
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(EXPORT ct_export
  FILE ctTargets.cmake
  NAMESPACE ct::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct
)

configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/ctConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/ctConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/ctConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/ctConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/ctConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct
)

if(CT_LIB_IS_TOP_LEVEL AND NOT TARGET clang-format)
  add_custom_target(clang-format
    COMMAND ${CMAKE_COMMAND} -E echo_append "Running clang-format on ct..."
    VERBATIM
  )
endif()

if(BUILD_TESTS)
  if(CT_LIB_IS_TOP_LEVEL)
    include(CTest)
  endif()
  find_package(GTest QUIET)
  if(TARGET GTest::gtest_main)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_rt_no_malloc_test.cpp")
      add_executable(ct_rt_no_malloc_test
        test/ct_rt_no_malloc_test.cpp
        ${CT_SOURCES}
      )
      target_include_directories(ct_rt_no_malloc_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
      )
      target_compile_features(ct_rt_no_malloc_test PRIVATE cxx_std_20)
      target_compile_definitions(ct_rt_no_malloc_test PRIVATE
        EIGEN_RUNTIME_NO_MALLOC
        $<$<BOOL:${CT_HAVE_HPIPM}>:CT_USE_HPIPM>
      )
      target_compile_options(ct_rt_no_malloc_test PRIVATE -UNDEBUG)
      target_link_libraries(ct_rt_no_malloc_test PRIVATE
        Eigen3::Eigen
        ${CT_HPIPM_LIBS}
        GTest::gtest_main
      )
      ct_apply_internal_compile_options(ct_rt_no_malloc_test)
      add_test(NAME ct_rt_no_malloc_test COMMAND ct_rt_no_malloc_test)
    endif()

    if(TARGET ct::optcon AND
       EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_dyn_equivalence_test.cpp")
      add_executable(ct_dyn_equivalence_test
        test/ct_dyn_equivalence_test.cpp
      )
      target_compile_definitions(ct_dyn_equivalence_test PRIVATE
        $<$<BOOL:${CT_HAVE_HPIPM}>:CT_USE_HPIPM>
      )
      target_link_libraries(ct_dyn_equivalence_test PRIVATE
        ct::ct
        ct::optcon
        GTest::gtest_main
      )
      ct_apply_internal_compile_options(ct_dyn_equivalence_test)
      add_test(NAME ct_dyn_equivalence_test COMMAND ct_dyn_equivalence_test)
    endif()
  endif()
endif()
