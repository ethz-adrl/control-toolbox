
unset(CPPAD_INCLUDE_DIRS CACHE)
unset(CPPAD_LIBRARIES CACHE)

if(CPPAD_INCLUDES AND CPPAD_LIBRARIES)
  set(CPPAD_FIND_QUIETLY TRUE)
endif()

if(DEFINED CPPAD_HOME)

  find_path(CPPAD_INCLUDE_DIR NAMES cppad/cppad.hpp
    PATHS  "${CPPAD_HOME}"
    NO_DEFAULT_PATH)

  find_library(CPPAD_IPOPT_LIBRARY
    cppad_ipopt
    PATHS  "${CPPAD_HOME}/lib"
    NO_DEFAULT_PATH)

  set(CPPAD_INCLUDE_DIRS ${CPPAD_INCLUDE_DIR})
  set(CPPAD_LIBRARIES ${CPPAD_IPOPT_LIBRARY})

else()

  find_package(PkgConfig)

  if( PKG_CONFIG_FOUND )
    pkg_check_modules( CPPAD QUIET cppad)
  endif()

  if( NOT CPPAD_FOUND )
    find_path(CPPAD_INCLUDE_DIR NAMES cppad/cppad.hpp
      HINTS  "$ENV{CPPAD_HOME}"
      "/usr/include" )

    find_library(CPPAD_IPOPT_LIBRARY
      cppad_ipopt
      HINTS "$ENV{CPPAD_HOME}/lib"
      "/usr/lib" )

    if( CPPAD_INCLUDE_DIR )
      set(CPPAD_INCLUDE_DIRS ${CPPAD_INCLUDE_DIR})
    endif()

    if( CPPAD_IPOPT_LIBRARY )
      set(CPPAD_LIBRARIES ${CPPAD_IPOPT_LIBRARY})
    endif()

    include(FindPackageHandleStandardArgs)
    # handle the QUIETLY and REQUIRED arguments and set CPPAD_FOUND to TRUE
    # if all listed variables are TRUE
    find_package_handle_standard_args(CppAD  DEFAULT_MSG
      CPPAD_INCLUDE_DIRS)

    mark_as_advanced(CPPAD_INCLUDE_DIRS CPPAD_LIBRARIES)

  endif()
endif()

if( CPPAD_FOUND AND NOT CPPAD_FIND_QUIETLY )
  message(STATUS "package CppAD found")
endif()
