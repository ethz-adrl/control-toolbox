cmake_minimum_required(VERSION 3.20)
project(ct_models VERSION 4.0.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(CT_MODELS_BUILD_TESTS "Build ct_models unit tests" ${BUILD_TESTS})

if(NOT TARGET ct::ct)
  find_package(ct REQUIRED HINTS "${CMAKE_CURRENT_LIST_DIR}/..")
endif()

add_library(ct_models INTERFACE)
add_library(ct::models ALIAS ct_models)
set_target_properties(ct_models PROPERTIES EXPORT_NAME models)
target_compile_features(ct_models INTERFACE cxx_std_20)
target_include_directories(ct_models INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_compile_definitions(ct_models INTERFACE
  $<BUILD_INTERFACE:CT_MODELS_SOURCE_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets">
)
if(TARGET ct::ct)
  target_link_libraries(ct_models INTERFACE ct::ct)
endif()

install(DIRECTORY include/ct
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY assets
  DESTINATION ${CMAKE_INSTALL_DATADIR}/ct_models
)
install(TARGETS ct_models
  EXPORT ct_models_export
)
install(EXPORT ct_models_export
  FILE ct_modelsTargets.cmake
  NAMESPACE ct::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_models
)

configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/ct_modelsConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/ct_modelsConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_models
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/ct_modelsConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/ct_modelsConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/ct_modelsConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct_models
)

if(CT_MODELS_BUILD_TESTS)
  find_package(GTest QUIET)
  if(TARGET GTest::gtest_main)
  add_executable(ct_models_test test/ct_models_test.cpp)
  target_link_libraries(ct_models_test PRIVATE ct::models GTest::gtest_main)
  if(TARGET ct_pinocchio)
    target_compile_definitions(ct_models_test PRIVATE CT_USE_PINOCCHIO)
    target_link_libraries(ct_models_test PRIVATE ct::pinocchio)
  endif()
  if(TARGET ct_mujoco)
    target_compile_definitions(ct_models_test PRIVATE CT_USE_MUJOCO)
    target_link_libraries(ct_models_test PRIVATE ct::mujoco)
    find_package(mujoco QUIET)
    if(TARGET mujoco::mujoco)
      target_link_libraries(ct_models_test PRIVATE mujoco::mujoco)
    elseif(CT_MUJOCO_INCLUDE_DIR AND
           NOT CT_MUJOCO_INCLUDE_DIR MATCHES "\\.framework$")
      target_include_directories(ct_models_test SYSTEM PRIVATE
                                 "${CT_MUJOCO_INCLUDE_DIR}")
    else()
      find_path(_CT_MODELS_MJ_INC NAMES mujoco/mujoco.h
                HINTS /opt/mujoco PATH_SUFFIXES include)
      if(_CT_MODELS_MJ_INC)
        target_include_directories(ct_models_test SYSTEM PRIVATE
                                   "${_CT_MODELS_MJ_INC}")
      endif()
    endif()
  endif()
  if(COMMAND ct_apply_strict_compile_options)
    ct_apply_strict_compile_options(ct_models_test)
  endif()
  add_test(NAME ct_models_test COMMAND ct_models_test)
  endif()
endif()
