# CLANG-FORMAT target for ct_core and ct_optcon (excludes generated code, ct_rbd, ct_models)

function(filter_ct_directories all_items exclude_dir)
  foreach(tmp_path IN LISTS ${all_items})
    if("${tmp_path}" MATCHES "${exclude_dir}")
      list(REMOVE_ITEM ${all_items} "${tmp_path}")
    endif()
  endforeach()
  set(${all_items} "${${all_items}}" PARENT_SCOPE)
endfunction()

function(ct_get_all_srcs add_headers)
  set(extensions
    "${CMAKE_SOURCE_DIR}/ct/*.cpp"
    "${CMAKE_SOURCE_DIR}/ct_core/*.cpp"
    "${CMAKE_SOURCE_DIR}/ct_optcon/*.cpp"
  )
  if(add_headers)
    list(APPEND extensions
      "${CMAKE_SOURCE_DIR}/ct/*.hpp"
      "${CMAKE_SOURCE_DIR}/ct/*.h"
      "${CMAKE_SOURCE_DIR}/ct_core/*.hpp"
      "${CMAKE_SOURCE_DIR}/ct_core/*.h"
      "${CMAKE_SOURCE_DIR}/ct_optcon/*.hpp"
      "${CMAKE_SOURCE_DIR}/ct_optcon/*.h"
    )
  endif()

  file(GLOB_RECURSE all_cxx_source_files ${extensions})

  filter_ct_directories(all_cxx_source_files "/external/")
  filter_ct_directories(all_cxx_source_files "/generated/")
  filter_ct_directories(all_cxx_source_files "/templates/")
  filter_ct_directories(all_cxx_source_files "\\.tpl\\.cpp")

  set(ALL_CXX_SOURCE_FILES "${all_cxx_source_files}" PARENT_SCOPE)
endfunction()

ct_get_all_srcs(TRUE)
find_program(CLANG_FORMAT_BIN "clang-format")
if(NOT CLANG_FORMAT_BIN)
  message(STATUS "clang-format not found.")
  add_custom_target(clang-format
    COMMAND ${CMAKE_COMMAND} -E echo_append "clang-format executable not found"
    VERBATIM
  )
else()
  message(STATUS "Found clang-format: ${CLANG_FORMAT_BIN}")
  add_custom_target(clang-format
    COMMAND ${CLANG_FORMAT_BIN} -i --style=file ${ALL_CXX_SOURCE_FILES}
    VERBATIM
  )
endif()
