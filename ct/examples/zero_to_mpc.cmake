# Curated Zero-to-MPC examples using ct::ct, ct::models, and optional ct::pinocchio.
if(TARGET ct AND TARGET ct_models)
  add_executable(ct_ex_01_pendulum_mpc ct/examples/01_zero_to_mpc_pendulum.cpp)
  target_link_libraries(ct_ex_01_pendulum_mpc PRIVATE ct::ct ct::models)
  ct_apply_strict_compile_options(ct_ex_01_pendulum_mpc)

  add_executable(ct_ex_02_quadrotor_load ct/examples/02_quadrotor_swung_load.cpp)
  target_link_libraries(ct_ex_02_quadrotor_load PRIVATE ct::ct ct::models)
  ct_apply_strict_compile_options(ct_ex_02_quadrotor_load)

  if(TARGET ct_pinocchio)
    add_executable(ct_ex_03_panda_mpc ct/examples/03_panda_taskspace_mpc.cpp)
    target_link_libraries(ct_ex_03_panda_mpc PRIVATE ct::pinocchio ct::models)
    ct_apply_strict_compile_options(ct_ex_03_panda_mpc)

    add_executable(ct_ex_04_dual_arm_mpc ct/examples/04_dual_arm_bimanual_mpc.cpp)
    target_link_libraries(ct_ex_04_dual_arm_mpc PRIVATE ct::pinocchio ct::models)
    ct_apply_strict_compile_options(ct_ex_04_dual_arm_mpc)

    add_executable(ct_ex_05_anymal_canyon ct/examples/05_anymal_canyon_jump.cpp)
    target_link_libraries(ct_ex_05_anymal_canyon PRIVATE ct::pinocchio ct::models)
    ct_apply_strict_compile_options(ct_ex_05_anymal_canyon)

    add_executable(ct_ex_07_panda_gaze ct/examples/07_panda_gaze_mpc.cpp)
    target_link_libraries(ct_ex_07_panda_gaze PRIVATE ct::pinocchio ct::models)
    ct_apply_strict_compile_options(ct_ex_07_panda_gaze)

    add_executable(ct_ex_08_panda_cluttered
                   ct/examples/08_panda_cluttered_reaching.cpp)
    target_link_libraries(ct_ex_08_panda_cluttered
                          PRIVATE ct::pinocchio ct::models)
    ct_apply_strict_compile_options(ct_ex_08_panda_cluttered)
  endif()

  if(TARGET ct_mujoco)
    find_package(mujoco QUIET)
    add_executable(ct_ex_06_mujoco_panda_push ct/examples/06_mujoco_panda_push.cpp)
    target_link_libraries(ct_ex_06_mujoco_panda_push PRIVATE ct::mujoco ct::models)
    if(TARGET mujoco::mujoco)
      target_link_libraries(ct_ex_06_mujoco_panda_push PRIVATE mujoco::mujoco)
    elseif(CT_MUJOCO_LIBRARY)
      if(CT_MUJOCO_INCLUDE_DIR AND NOT CT_MUJOCO_INCLUDE_DIR MATCHES "\\.framework$")
        target_include_directories(ct_ex_06_mujoco_panda_push SYSTEM PRIVATE
                                   "${CT_MUJOCO_INCLUDE_DIR}")
      endif()
      target_link_libraries(ct_ex_06_mujoco_panda_push PRIVATE
                            "${CT_MUJOCO_LIBRARY}")
    endif()
    ct_apply_strict_compile_options(ct_ex_06_mujoco_panda_push)
  endif()
endif()
