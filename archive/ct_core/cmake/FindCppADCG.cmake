
if(CPPADCG_INCLUDES AND CPPADCG_LIBRARIES)
  set(CPPADCG_FIND_QUIETLY TRUE)
endif()

if(DEFINED CPPADCG_HOME)

  find_path(CPPADCG_INCLUDE_DIR NAMES cppadcg/cppadcg.hpp
    PATHS  "${CPPADCG_HOME}"
    NO_DEFAULT_PATH)

  set(CPPADCG_INCLUDE_DIRS ${CPPADCG_INCLUDE_DIR})
  set(CPPADCG_LIBRARIES ${CPPADCG_LIBRARY})

else()

  find_package(PkgConfig)

  if( PKG_CONFIG_FOUND )
    pkg_check_modules( CPPADCG QUIET cppadcg)
  endif()

  if( NOT CPPADCG_FOUND )
    find_path(CPPADCG_INCLUDE_DIR NAMES cppadcg/cppadcg.hpp
      HINTS  "$ENV{CPPADCG_HOME}"
      "/usr/include" )

    if( CPPADCG_INCLUDE_DIR )
      set(CPPADCG_INCLUDE_DIRS ${CPPADCG_INCLUDE_DIR} ${CLANG_INCLUDE_DIRS})
    endif()

    if( CPPADCG_LIBRARY )
      set(CPPADCG_LIBRARIES ${CPPADCG_LIBRARY})
    endif()

    include(FindPackageHandleStandardArgs)
    # handle the QUIETLY and REQUIRED arguments and set CPPADCG_FOUND to TRUE
    # if all listed variables are TRUE
    find_package_handle_standard_args(CppADCG  DEFAULT_MSG
      CPPADCG_INCLUDE_DIRS)

    mark_as_advanced(CPPADCG_INCLUDE_DIRS CPPADCG_LIBRARIES)

  endif()
endif()

if( CPPADCG_FOUND AND NOT CPPADCG_FIND_QUIETLY )
  message(STATUS "package CppADCG found")
endif()
