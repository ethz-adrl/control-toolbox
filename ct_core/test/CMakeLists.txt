macro(package_add_test TESTNAME)
  add_executable(${TESTNAME} ${ARGN})
  target_link_libraries(${TESTNAME} PRIVATE GTest::gtest GTest::gtest_main ct::core)
  ct_apply_internal_compile_options(${TESTNAME})
  add_test(NAME ${TESTNAME} COMMAND ${TESTNAME})
  set_target_properties(${TESTNAME} PROPERTIES FOLDER test)
  list(APPEND UNIT_TEST_TARGETS ${TESTNAME})
endmacro()

if(BUILD_TESTS)
  package_add_test(NoiseTest NoiseTest.cpp)
  package_add_test(SecondOrderSystemTest SecondOrderSystemTest.cpp)
  package_add_test(ControlTest control/ControlTest.cpp)
  package_add_test(IntegrationTest integration/IntegrationTest.cpp)
  package_add_test(IntegratorComparison integration/IntegratorComparison.cpp)
  package_add_test(SymplecticIntegrationTest
    integration/SymplecticIntegrationTest.cpp)
  package_add_test(SystemDiscretizerTest integration/SystemDiscretizerTest.cpp)
  package_add_test(InterpolationTest InterpolationTest.cpp)
  package_add_test(DiscreteArrayTest DiscreteArrayTest.cpp)
  package_add_test(DiscreteTrajectoryTest DiscreteTrajectoryTest.cpp)
  package_add_test(LinspaceTest LinspaceTest.cpp)
  package_add_test(SwitchingTest switching/SwitchingTest.cpp)
  package_add_test(SwitchedControlledSystemTest
    switching/SwitchedControlledSystemTest.cpp)
  package_add_test(SwitchedDiscreteControlledSystemTest
    switching/SwitchedDiscreteControlledSystemTest.cpp)
  package_add_test(MatrixInversionTest math/MatrixInversionTest.cpp)
  if(CPPADCG)
    package_add_test(AutoDiffLinearizerTest AutoDiffLinearizerTest.cpp)
    package_add_test(CodegenTests CodegenTests.cpp)
  endif()

  if(USE_PRESPEC)
    package_add_test(IntegrationTestPrespec
      integration/IntegrationTestPrespec.cpp)
    package_add_test(IntegratorComparisonPrespec
      integration/IntegratorComparisonPrespec.cpp)
  endif()

  add_custom_target(run_ct_core_tests DEPENDS ${UNIT_TEST_TARGETS})
  add_custom_command(TARGET run_ct_core_tests
    COMMENT "Running ct_core unit tests"
    POST_BUILD COMMAND ${PROJECT_SOURCE_DIR}/../ct/run_tests.py
      ${CMAKE_CURRENT_BINARY_DIR} ${UNIT_TEST_TARGETS}
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
  )

  include(GNUInstallDirs)
  install(
    TARGETS ${UNIT_TEST_TARGETS}
    RUNTIME DESTINATION ${CMAKE_INSTALL_LIBDIR}/ct_core
  )
endif()
