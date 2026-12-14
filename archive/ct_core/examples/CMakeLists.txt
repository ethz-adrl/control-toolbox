set(core_ex_TARGETS
  ex_DampedOscillatorCustomController
  ex_DampedOscillator
  ex_MasspointIntegration
  ex_Quadrotor
)

add_executable(ex_DampedOscillatorCustomController
  src/DampedOscillatorCustomController.cpp)
add_executable(ex_DampedOscillator src/DampedOscillator.cpp)
add_executable(ex_MasspointIntegration src/MasspointIntegration.cpp)
add_executable(ex_Quadrotor src/Quadrotor.cpp)

foreach(ex_target IN LISTS core_ex_TARGETS)
  target_include_directories(${ex_target} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include")
  target_link_libraries(${ex_target} PRIVATE ct::core)
  ct_apply_internal_compile_options(${ex_target})
endforeach()

include(GNUInstallDirs)
install(
  TARGETS ${core_ex_TARGETS}
  RUNTIME DESTINATION ${CMAKE_INSTALL_LIBDIR}/ct_core
)
