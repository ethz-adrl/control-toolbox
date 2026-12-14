# clang-format and clang-tidy CMake targets (reusable from root or standalone ct/).

get_filename_component(_CT_DEV_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)

function(filter_ct_directories all_items exclude_dir)
  foreach(tmp_path IN LISTS ${all_items})
    if("${tmp_path}" MATCHES "${exclude_dir}")
      list(REMOVE_ITEM ${all_items} "${tmp_path}")
    endif()
  endforeach()
  set(${all_items} "${${all_items}}" PARENT_SCOPE)
endfunction()

set(_ct_format_globs
  "${_CT_DEV_ROOT}/ct/include/*.hpp"
  "${_CT_DEV_ROOT}/ct/src/*.cpp"
  "${_CT_DEV_ROOT}/ct/tools/*.cpp"
  "${_CT_DEV_ROOT}/ct/examples/*.cpp"
  "${_CT_DEV_ROOT}/ct/benchmarks/*.hpp"
  "${_CT_DEV_ROOT}/ct/benchmarks/*.cpp"
  "${_CT_DEV_ROOT}/ct/test/*.cpp"
  "${_CT_DEV_ROOT}/ct/python/*.cpp"
  "${_CT_DEV_ROOT}/ct_models/include/*.hpp"
  "${_CT_DEV_ROOT}/ct_models/test/*.cpp"
)
if(EXISTS "${_CT_DEV_ROOT}/ct_core" AND CT_BUILD_LEGACY)
  list(APPEND _ct_format_globs
    "${_CT_DEV_ROOT}/ct_core/*.cpp"
    "${_CT_DEV_ROOT}/ct_core/*.hpp"
    "${_CT_DEV_ROOT}/ct_core/*.h"
  )
endif()
if(EXISTS "${_CT_DEV_ROOT}/ct_optcon" AND CT_BUILD_LEGACY)
  list(APPEND _ct_format_globs
    "${_CT_DEV_ROOT}/ct_optcon/*.cpp"
    "${_CT_DEV_ROOT}/ct_optcon/*.hpp"
    "${_CT_DEV_ROOT}/ct_optcon/*.h"
  )
endif()

file(GLOB_RECURSE ALL_CXX_SOURCE_FILES ${_ct_format_globs})
filter_ct_directories(ALL_CXX_SOURCE_FILES "/external/")
filter_ct_directories(ALL_CXX_SOURCE_FILES "/generated/")
filter_ct_directories(ALL_CXX_SOURCE_FILES "/templates/")
filter_ct_directories(ALL_CXX_SOURCE_FILES "\\.tpl\\.cpp")

find_program(CLANG_FORMAT_BIN NAMES clang-format clang-format-21 clang-format-18)
if(CLANG_FORMAT_BIN AND NOT TARGET clang-format)
  message(STATUS "Found clang-format: ${CLANG_FORMAT_BIN}")
  add_custom_target(clang-format
    COMMAND ${CLANG_FORMAT_BIN} -i --style=file ${ALL_CXX_SOURCE_FILES}
    COMMENT "Formatting C++ sources with clang-format"
    VERBATIM
  )
  add_custom_target(check-format
    COMMAND ${CLANG_FORMAT_BIN} --dry-run --Werror --style=file ${ALL_CXX_SOURCE_FILES}
    COMMENT "Checking C++ formatting with clang-format"
    VERBATIM
  )
endif()

file(GLOB_RECURSE _CT_TIDY_FILES
  "${_CT_DEV_ROOT}/ct/src/*.cpp"
  "${_CT_DEV_ROOT}/ct/tools/*.cpp"
  "${_CT_DEV_ROOT}/ct/examples/*.cpp"
  "${_CT_DEV_ROOT}/ct/benchmarks/*.cpp"
)
find_program(CLANG_TIDY_BIN NAMES clang-tidy clang-tidy-21 clang-tidy-18)
find_program(XARGS_BIN NAMES xargs)
if(CLANG_TIDY_BIN AND NOT TARGET clang-tidy)
  include(ProcessorCount)
  ProcessorCount(_CT_NPROC)
  if(NOT _CT_NPROC OR _CT_NPROC EQUAL 0)
    set(_CT_NPROC 2)
  endif()
  message(STATUS "Found clang-tidy: ${CLANG_TIDY_BIN} (jobs=${_CT_NPROC})")
  if(XARGS_BIN)
    string(REPLACE ";" "\n" _CT_TIDY_NEWLINES "${_CT_TIDY_FILES}")
    file(WRITE "${CMAKE_BINARY_DIR}/ct_tidy_files.txt" "${_CT_TIDY_NEWLINES}\n")
    add_custom_target(clang-tidy
      COMMAND ${XARGS_BIN} -a "${CMAKE_BINARY_DIR}/ct_tidy_files.txt" -n 1 -P ${_CT_NPROC}
        ${CLANG_TIDY_BIN} -p "${CMAKE_BINARY_DIR}" --config-file=${_CT_DEV_ROOT}/.clang-tidy --quiet
      COMMENT "Running clang-tidy (${_CT_NPROC} parallel jobs) on ct::ct targets"
      VERBATIM
    )
  else()
    add_custom_target(clang-tidy
      COMMAND ${CLANG_TIDY_BIN}
        -p "${CMAKE_BINARY_DIR}"
        --config-file=${_CT_DEV_ROOT}/.clang-tidy
        --quiet
        ${_CT_TIDY_FILES}
      COMMENT "Running clang-tidy on ct::ct targets"
      VERBATIM
    )
  endif()
  add_custom_target(check-tidy DEPENDS clang-tidy)
endif()
