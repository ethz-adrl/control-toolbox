cmake_minimum_required(VERSION 3.20...3.31)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(CT_LIB_IS_TOP_LEVEL TRUE)
else()
  set(CT_LIB_IS_TOP_LEVEL FALSE)
endif()

if(NOT COMMAND ct_apply_strict_compile_options)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/compilerSettings.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/ct-cmake-helpers.cmake)
endif()

project(ct VERSION 4.0.0 LANGUAGES CXX)

if(CT_LIB_IS_TOP_LEVEL)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
  endif()
  if(NOT DEFINED CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
  endif()
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/clang-cxx-dev-tools.cmake)
endif()

option(BUILD_TESTS "Build Control Toolbox unit tests" ${CT_LIB_IS_TOP_LEVEL})
option(CT_ENABLE_HPIPM "Enable HPIPM/BLASFEO QP solver when found" ON)
option(CT_ENABLE_IPOPT "Enable optional IPOPT sparse DMS solver when found" ON)
option(CT_ENABLE_MUJOCO "Enable optional MuJoCo bridge when found" ON)
option(CT_ENABLE_PINOCCHIO "Enable optional Pinocchio rigid-body bridge when found" ON)
option(CT_BUILD_CLI "Build ct-solve JSON CLI tool" ON)
option(CT_BUILD_EXAMPLES "Build ct::ct minimal examples" ${BUILD_EXAMPLES})
option(CT_BUILD_BENCHMARKS "Build ct::ct standard benchmark executables" ${BUILD_EXAMPLES})
option(CT_BUILD_PYTHON "Build nanobind Python module _ct" OFF)

if(APPLE AND CT_LIB_IS_TOP_LEVEL)
  set(CMAKE_MACOSX_RPATH ON)
  set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
endif()
if(APPLE)
  list(APPEND CMAKE_PREFIX_PATH
    "/opt/homebrew/opt/eigen@3"
    "/usr/local/opt/eigen@3"
    "/opt/homebrew"
    "/usr/local"
  )
endif()
list(APPEND CMAKE_PREFIX_PATH "/opt" "/opt/blasfeo" "/opt/hpipm" "/opt/pinocchio" "/opt/mujoco")

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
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

set(CT_HAVE_IPOPT FALSE)
set(CT_IPOPT_LIBS "")
set(CT_IPOPT_INC_DIRS "")
set(CT_IPOPT_DEFS "")
if(CT_ENABLE_IPOPT)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(CT_IPOPT_PKG QUIET ipopt)
  endif()
  if(CT_IPOPT_PKG_FOUND)
    set(CT_HAVE_IPOPT TRUE)
    set(CT_IPOPT_LIBS ${CT_IPOPT_PKG_LINK_LIBRARIES})
    set(CT_IPOPT_INC_DIRS ${CT_IPOPT_PKG_INCLUDE_DIRS})
    set(CT_IPOPT_DEFS ${CT_IPOPT_PKG_CFLAGS_OTHER})
    message(STATUS "ct::ct enabled with IPOPT sparse DMS solver")
  else()
    find_path(CT_IPOPT_INCLUDE_DIR NAMES coin-or/IpIpoptApplication.hpp coin/IpIpoptApplication.hpp)
    find_library(CT_IPOPT_LIBRARY NAMES ipopt)
    if(CT_IPOPT_INCLUDE_DIR AND CT_IPOPT_LIBRARY)
      set(CT_HAVE_IPOPT TRUE)
      set(CT_IPOPT_LIBS "${CT_IPOPT_LIBRARY}")
      set(CT_IPOPT_INC_DIRS "${CT_IPOPT_INCLUDE_DIR}")
      set(CT_IPOPT_DEFS "-DHAVE_CSTDDEF")
      message(STATUS "ct::ct enabled with IPOPT sparse DMS solver")
    else()
      message(STATUS "ct::ct building without IPOPT (DmsSolver stub)")
    endif()
  endif()
endif()

set(CT_HAVE_MUJOCO FALSE)
set(CT_MUJOCO_USES_IMPORTED_TARGET FALSE)
set(CT_MUJOCO_LINK_TARGET "")
set(CT_MUJOCO_RAW_INC "")
if(CT_ENABLE_MUJOCO)
  find_package(mujoco QUIET)
  if(TARGET mujoco::mujoco)
    set(CT_HAVE_MUJOCO TRUE)
    set(CT_MUJOCO_USES_IMPORTED_TARGET TRUE)
    set(CT_MUJOCO_LINK_TARGET mujoco::mujoco)
  else()
    set(_CT_MJ_PREFIXES ${CMAKE_PREFIX_PATH})
    if(DEFINED ENV{CMAKE_PREFIX_PATH} AND NOT "$ENV{CMAKE_PREFIX_PATH}" STREQUAL "")
      file(TO_CMAKE_PATH "$ENV{CMAKE_PREFIX_PATH}" _CT_ENV_PREFIXES)
      list(APPEND _CT_MJ_PREFIXES ${_CT_ENV_PREFIXES})
    endif()
    set(_CT_MJ_HINTS "")
    foreach(_ct_p IN LISTS _CT_MJ_PREFIXES)
      list(APPEND _CT_MJ_HINTS "${_ct_p}" "${_ct_p}/lib" "${_ct_p}/Frameworks"
                              "${_ct_p}/mujoco" "${_ct_p}/mujoco/lib" "${_ct_p}/mujoco/Frameworks")
    endforeach()
    if(APPLE)
      list(APPEND _CT_MJ_HINTS "/Library/Frameworks")
    endif()
    find_path(CT_MUJOCO_INCLUDE_DIR NAMES mujoco/mujoco.h
              HINTS ${_CT_MJ_HINTS} PATH_SUFFIXES include)
    find_library(CT_MUJOCO_LIBRARY NAMES mujoco
                 HINTS ${_CT_MJ_HINTS} PATH_SUFFIXES lib Frameworks)
    if(APPLE AND CT_MUJOCO_LIBRARY MATCHES "\\.framework$")
      if(EXISTS "${CT_MUJOCO_LIBRARY}/Headers/mujoco.h")
        set(CT_HAVE_MUJOCO TRUE)
        set(CT_MUJOCO_LINK_TARGET "${CT_MUJOCO_LIBRARY}")
        get_filename_component(CT_MUJOCO_FRAMEWORK_DIR "${CT_MUJOCO_LIBRARY}" DIRECTORY)
      endif()
    elseif(CT_MUJOCO_LIBRARY AND CT_MUJOCO_INCLUDE_DIR)
      set(CT_HAVE_MUJOCO TRUE)
      set(CT_MUJOCO_LINK_TARGET "${CT_MUJOCO_LIBRARY}")
      set(CT_MUJOCO_RAW_INC "${CT_MUJOCO_INCLUDE_DIR}")
    endif()
  endif()
  if(CT_HAVE_MUJOCO)
    message(STATUS "ct::mujoco enabled")
  endif()
endif()

set(CT_HAVE_PINOCCHIO FALSE)
if(CT_ENABLE_PINOCCHIO)
  find_package(pinocchio QUIET)
  if(TARGET pinocchio::pinocchio)
    set(CT_HAVE_PINOCCHIO TRUE)
    message(STATUS "ct::pinocchio enabled")
  endif()
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CT_SOURCES
  src/constraints.cpp
  src/control.cpp
  src/cost.cpp
  src/dynamics.cpp
  src/filter.cpp
  src/geometry.cpp
  src/gnms.cpp
  src/ilqr.cpp
  src/io.cpp
  src/lqoc.cpp
  src/lqr.cpp
  src/mpc.cpp
  src/options.cpp
)

add_library(ct ${CT_SOURCES})
add_library(ct::ct ALIAS ct)

set_target_properties(ct PROPERTIES
  EXPORT_NAME ct
  POSITION_INDEPENDENT_CODE ON
)

target_compile_features(ct PUBLIC cxx_std_20)
target_include_directories(ct PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(ct PUBLIC Eigen3::Eigen PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
if(CT_HAVE_HPIPM)
  target_compile_definitions(ct PRIVATE CT_USE_HPIPM)
  target_link_libraries(ct PRIVATE ${CT_HPIPM_LIBS})
endif()
ct_apply_strict_compile_options(ct)

add_library(ct_dms src/dms.cpp)
add_library(ct::dms ALIAS ct_dms)
set_target_properties(ct_dms PROPERTIES
  EXPORT_NAME dms
  POSITION_INDEPENDENT_CODE ON
)
target_link_libraries(ct_dms PUBLIC ct)
if(CT_HAVE_IPOPT)
  target_compile_definitions(ct_dms PRIVATE CT_USE_IPOPT)
  if(CT_IPOPT_DEFS)
    target_compile_options(ct_dms PRIVATE ${CT_IPOPT_DEFS})
  endif()
  if(CT_IPOPT_INC_DIRS)
    target_include_directories(ct_dms SYSTEM PRIVATE ${CT_IPOPT_INC_DIRS})
  endif()
  target_link_libraries(ct_dms PRIVATE ${CT_IPOPT_LIBS})
endif()
ct_apply_strict_compile_options(ct_dms)

if(CT_HAVE_MUJOCO)
  add_library(ct_mujoco src/mujoco_bridge.cpp)
  add_library(ct::mujoco ALIAS ct_mujoco)
  set_target_properties(ct_mujoco PROPERTIES
    EXPORT_NAME mujoco
    POSITION_INDEPENDENT_CODE ON
  )
  target_link_libraries(ct_mujoco PUBLIC ct PRIVATE ${CT_MUJOCO_LINK_TARGET})
  if(CT_MUJOCO_RAW_INC)
    target_include_directories(ct_mujoco SYSTEM PRIVATE "${CT_MUJOCO_RAW_INC}")
  endif()
  if(APPLE AND CT_MUJOCO_FRAMEWORK_DIR)
    # CMake emits -F automatically for linked .framework targets, but does not
    # emit LC_RPATH entries for framework directories on macOS.
    target_link_options(ct_mujoco INTERFACE "-Wl,-rpath,${CT_MUJOCO_FRAMEWORK_DIR}")
  elseif(APPLE AND CT_MUJOCO_LIBRARY)
    get_filename_component(_CT_MJ_LIB_DIR "${CT_MUJOCO_LIBRARY}" DIRECTORY)
    target_link_options(ct_mujoco INTERFACE "$<BUILD_INTERFACE:-Wl,-rpath,${_CT_MJ_LIB_DIR}>")
  endif()
  ct_apply_strict_compile_options(ct_mujoco)
endif()

if(CT_HAVE_PINOCCHIO)
  add_library(ct_pinocchio
    src/pinocchio_bridge.cpp
    src/pinocchio_aba.cpp
    src/pinocchio_derivs.cpp
  )
  add_library(ct::pinocchio ALIAS ct_pinocchio)
  set_target_properties(ct_pinocchio PROPERTIES
    EXPORT_NAME pinocchio
    POSITION_INDEPENDENT_CODE ON
  )
  target_link_libraries(ct_pinocchio PUBLIC ct PRIVATE pinocchio::pinocchio)
  ct_apply_strict_compile_options(ct_pinocchio)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(ct_pinocchio PRIVATE -Wno-psabi -g0)
  endif()
endif()

if(CT_BUILD_CLI)
  add_executable(ct-solve tools/ct_solve.cpp)
  target_link_libraries(ct-solve PRIVATE ct)
  ct_apply_strict_compile_options(ct-solve)
  if(CT_BUILD_PYTHON AND SKBUILD)
    install(TARGETS ct-solve RUNTIME DESTINATION ct/bin COMPONENT python)
  else()
    install(TARGETS ct-solve RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  endif()
endif()

if(CT_BUILD_EXAMPLES)
  add_executable(ct_ex_lqr_pendulum examples/lqr_pendulum.cpp)
  target_link_libraries(ct_ex_lqr_pendulum PRIVATE ct)
  ct_apply_strict_compile_options(ct_ex_lqr_pendulum)

  add_executable(ct_ex_ilqr_box_pendulum examples/ilqr_box_pendulum.cpp)
  target_link_libraries(ct_ex_ilqr_box_pendulum PRIVATE ct)
  ct_apply_strict_compile_options(ct_ex_ilqr_box_pendulum)

  add_executable(ct_ex_ekf_diff_drive examples/ekf_diff_drive.cpp)
  target_link_libraries(ct_ex_ekf_diff_drive PRIVATE ct)
  ct_apply_strict_compile_options(ct_ex_ekf_diff_drive)

  add_executable(ct_ex_dob_stiction_robot examples/dob_stiction_robot.cpp)
  target_link_libraries(ct_ex_dob_stiction_robot PRIVATE ct)
  ct_apply_strict_compile_options(ct_ex_dob_stiction_robot)

  if(CT_HAVE_MUJOCO)
    add_executable(ct_ex_mujoco_cartpole_mpc examples/mujoco_cartpole_mpc.cpp)
    target_link_libraries(ct_ex_mujoco_cartpole_mpc PRIVATE ct_mujoco)
    ct_apply_strict_compile_options(ct_ex_mujoco_cartpole_mpc)
  endif()
endif()

if(CT_BUILD_BENCHMARKS)
  add_executable(ct_bench_double_pendulum
    benchmarks/double_pendulum_benchmark.cpp)
  target_link_libraries(ct_bench_double_pendulum PRIVATE ct)
  ct_apply_strict_compile_options(ct_bench_double_pendulum)

  add_executable(ct_bench_quadrotor
    benchmarks/quadrotor_benchmark.cpp)
  target_link_libraries(ct_bench_quadrotor PRIVATE ct)
  ct_apply_strict_compile_options(ct_bench_quadrotor)

  add_executable(ct_bench_integrators
    benchmarks/integrator_benchmark.cpp)
  target_link_libraries(ct_bench_integrators PRIVATE ct)
  ct_apply_strict_compile_options(ct_bench_integrators)

  add_executable(ct_bench_gnms_globalization
    benchmarks/gnms_globalization_benchmark.cpp)
  target_link_libraries(ct_bench_gnms_globalization PRIVATE ct)
  ct_apply_strict_compile_options(ct_bench_gnms_globalization)
endif()

if(CT_BUILD_PYTHON)
  find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
  execute_process(
    COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
    OUTPUT_STRIP_TRAILING_WHITESPACE
    OUTPUT_VARIABLE NB_DIR
    RESULT_VARIABLE NB_RES
  )
  if(NOT NB_RES EQUAL 0)
    message(FATAL_ERROR "nanobind cmake directory not found")
  endif()
  list(APPEND CMAKE_PREFIX_PATH "${NB_DIR}")
  find_package(nanobind CONFIG REQUIRED)

  nanobind_add_module(_ct NB_SUPPRESS_WARNINGS python/bindings.cpp)
  ct_apply_strict_compile_options(_ct)
  if(CT_STRICT_WARNINGS)
    # CPython/nanobind macros (NB_MODULE, Py_DECREF) expand to C-style casts.
    target_compile_options(_ct PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wno-old-style-cast -Wno-cast-qual>
    )
  endif()
  target_link_libraries(_ct PRIVATE ct ct_dms)
  set_target_properties(_ct PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  if(CT_HAVE_MUJOCO)
    target_compile_definitions(_ct PRIVATE CT_USE_MUJOCO)
    target_link_libraries(_ct PRIVATE ct_mujoco)
  endif()
  if(CT_HAVE_PINOCCHIO)
    target_compile_definitions(_ct PRIVATE CT_USE_PINOCCHIO)
    target_link_libraries(_ct PRIVATE ct_pinocchio)
  endif()
  if(CT_HAVE_IPOPT)
    target_compile_definitions(_ct PRIVATE CT_USE_IPOPT)
  endif()
  install(TARGETS _ct LIBRARY DESTINATION ct COMPONENT python)
  if(BUILD_SHARED_LIBS)
    install(TARGETS ct ct_dms
      LIBRARY DESTINATION ct COMPONENT python
      RUNTIME DESTINATION ct COMPONENT python
    )
    if(CT_HAVE_MUJOCO)
      install(TARGETS ct_mujoco
        LIBRARY DESTINATION ct COMPONENT python
        RUNTIME DESTINATION ct COMPONENT python
      )
    endif()
    if(CT_HAVE_PINOCCHIO)
      install(TARGETS ct_pinocchio
        LIBRARY DESTINATION ct COMPONENT python
        RUNTIME DESTINATION ct COMPONENT python
      )
    endif()
  endif()
  nanobind_add_stub(
    _ct_stub
    MODULE _ct
    OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/_ct.pyi"
    PYTHON_PATH "$<TARGET_FILE_DIR:_ct>"
    DEPENDS _ct
  )
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/_ct.pyi"
    DESTINATION ct
    COMPONENT python
  )
  install(FILES python/ct/py.typed
    DESTINATION ct
    COMPONENT python
  )
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../ct_models/assets")
    install(DIRECTORY ../ct_models/assets
      DESTINATION ct
      COMPONENT python
    )
  endif()
endif()

install(DIRECTORY include/ct
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(TARGETS ct ct_dms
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

if(CT_HAVE_MUJOCO)
  install(TARGETS ct_mujoco
    EXPORT ct_mujoco_export
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
  install(EXPORT ct_mujoco_export
    FILE ct_mujocoTargets.cmake
    NAMESPACE ct::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct
  )
endif()

if(CT_HAVE_PINOCCHIO)
  install(TARGETS ct_pinocchio
    EXPORT ct_pinocchio_export
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
  install(EXPORT ct_pinocchio_export
    FILE ct_pinocchioTargets.cmake
    NAMESPACE ct::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ct
  )
endif()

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



if(BUILD_TESTS)
  if(CT_LIB_IS_TOP_LEVEL)
    include(CTest)
  endif()
  find_package(GTest QUIET)
  if(TARGET GTest::gtest_main)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_test_dyn_plugin.cpp")
      add_library(ct_test_dyn_plugin SHARED test/ct_test_dyn_plugin.cpp)
      target_compile_features(ct_test_dyn_plugin PRIVATE cxx_std_20)
    endif()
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
        $<$<TARGET_EXISTS:ct_test_dyn_plugin>:CT_TEST_DYN_PLUGIN_PATH="$<TARGET_FILE:ct_test_dyn_plugin>">
      )
      target_compile_options(ct_rt_no_malloc_test PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/UNDEBUG>
        $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-UNDEBUG>
      )
      target_link_libraries(ct_rt_no_malloc_test PRIVATE
        Eigen3::Eigen
        ${CT_HPIPM_LIBS}
        ${CMAKE_DL_LIBS}
        GTest::gtest_main
      )
      ct_apply_strict_compile_options(ct_rt_no_malloc_test)
      if(TARGET ct_test_dyn_plugin)
        add_dependencies(ct_rt_no_malloc_test ct_test_dyn_plugin)
      endif()
      add_test(NAME ct_rt_no_malloc_test COMMAND ct_rt_no_malloc_test)
    endif()

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_numerics_test.cpp")
      add_executable(ct_numerics_test test/ct_numerics_test.cpp)
      target_compile_definitions(ct_numerics_test PRIVATE
        $<$<BOOL:${CT_HAVE_HPIPM}>:CT_USE_HPIPM>
        $<$<TARGET_EXISTS:ct_test_dyn_plugin>:CT_TEST_DYN_PLUGIN_PATH="$<TARGET_FILE:ct_test_dyn_plugin>">
      )
      if(TARGET ct_test_dyn_plugin)
        add_dependencies(ct_numerics_test ct_test_dyn_plugin)
      endif()
      target_link_libraries(ct_numerics_test PRIVATE
        ct::ct
        GTest::gtest_main
      )
      ct_apply_strict_compile_options(ct_numerics_test)
      add_test(NAME ct_numerics_test COMMAND ct_numerics_test)
    endif()

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_dms_test.cpp")
      add_executable(ct_dms_test test/ct_dms_test.cpp)
      target_link_libraries(ct_dms_test PRIVATE
        ct::dms
        GTest::gtest_main
      )
      ct_apply_strict_compile_options(ct_dms_test)
      add_test(NAME ct_dms_test COMMAND ct_dms_test)
    endif()

    if(CT_HAVE_MUJOCO AND
       EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_mujoco_test.cpp")
      add_executable(ct_mujoco_test test/ct_mujoco_test.cpp)
      target_link_libraries(ct_mujoco_test PRIVATE
        ct::mujoco
        GTest::gtest_main
      )
      ct_apply_strict_compile_options(ct_mujoco_test)
      add_test(NAME ct_mujoco_test COMMAND ct_mujoco_test)
    endif()

    if(CT_HAVE_PINOCCHIO AND
       EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/ct_pinocchio_test.cpp")
      add_executable(ct_pinocchio_test
        test/ct_pinocchio_test.cpp
        src/pinocchio_bridge.cpp
        src/pinocchio_aba.cpp
        src/pinocchio_derivs.cpp
        ${CT_SOURCES}
      )
      target_include_directories(ct_pinocchio_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
      )
      target_compile_definitions(ct_pinocchio_test PRIVATE
        EIGEN_RUNTIME_NO_MALLOC
        $<$<BOOL:${CT_HAVE_HPIPM}>:CT_USE_HPIPM>
      )
      target_compile_options(ct_pinocchio_test PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/UNDEBUG>
        $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-UNDEBUG>
      )
      target_link_libraries(ct_pinocchio_test PRIVATE
        Eigen3::Eigen
        pinocchio::pinocchio
        ${CT_HPIPM_LIBS}
        Threads::Threads
        ${CMAKE_DL_LIBS}
        GTest::gtest_main
      )
      ct_apply_strict_compile_options(ct_pinocchio_test)
      if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        target_compile_options(ct_pinocchio_test PRIVATE -Wno-psabi -g0)
      endif()
      add_test(NAME ct_pinocchio_test COMMAND ct_pinocchio_test)
    endif()

    if(CT_BUILD_BENCHMARKS)
      add_test(NAME ct_bench_double_pendulum COMMAND ct_bench_double_pendulum)
      add_test(NAME ct_bench_quadrotor COMMAND ct_bench_quadrotor)
      add_test(NAME ct_bench_integrators COMMAND ct_bench_integrators)
      add_test(NAME ct_bench_gnms_globalization COMMAND ct_bench_gnms_globalization)
    endif()
  endif()
endif()
