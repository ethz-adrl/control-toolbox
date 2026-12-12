set(CT_OPTCON_EXAMPLE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
set(ct_optcon_EXAMPLES_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated_include")
file(MAKE_DIRECTORY "${ct_optcon_EXAMPLES_GEN_DIR}")
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/exampleDir.h.in
  ${ct_optcon_EXAMPLES_GEN_DIR}/exampleDir.h
)

set(optcon_ex_TARGETS "")

if(HPIPM)
  add_executable(ex_NLOC_boxConstrained NLOC_boxConstrained.cpp)
  list(APPEND optcon_ex_TARGETS ex_NLOC_boxConstrained)

  if(CPPADCG)
    add_executable(ex_NLOC_generalConstrained NLOC_generalConstrained.cpp)
    list(APPEND optcon_ex_TARGETS ex_NLOC_generalConstrained)
  endif()
endif()

foreach(ex_target IN LISTS optcon_ex_TARGETS)
  target_include_directories(${ex_target} PRIVATE
    "${ct_optcon_EXAMPLES_GEN_DIR}"
    "${ct_core_EXAMPLES_INCLUDE_DIR}"
  )
  target_link_libraries(${ex_target} PRIVATE ct::optcon)
  ct_apply_internal_compile_options(${ex_target})
endforeach()

include(GNUInstallDirs)
install(
  TARGETS ${optcon_ex_TARGETS}
  RUNTIME DESTINATION ${CMAKE_INSTALL_LIBDIR}/ct_optcon
)
