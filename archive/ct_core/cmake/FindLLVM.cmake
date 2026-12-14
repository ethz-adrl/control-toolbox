
if(LLVM_FIND_VERSION AND LLVM_FIND_VERSION_MAJOR LESS 4 AND NOT LLVM_FIND_VERSION_MINOR)
  message(FATAL_ERROR "When requesting a specific version of LLVM higher or equal to 7.0 you should only proide the major version, on LLVM versions lower than 4.0, you must provide at least the major and minor version numbers, e.g., 3.8")
endif()

# Lets make sure cache doesn't ruin the day
unset(LLVM_CONFIG CACHE)
unset(LLVM_FOUND CACHE)
unset(LLVM_FOUND CACHE)
unset(LLVM_INCLUDE_DIRS CACHE)
unset(LLVM_LIBRARY_DIRS CACHE)
unset(LLVM_CFLAGS CACHE)
unset(LLVM_LDFLAGS CACHE)
unset(LLVM_MODULE_LIBS CACHE)

macro(find_llvm_iteratively)
  if(NOT LLVM_CONFIG AND NOT LLVM_FIND_VERSION_EXACT)
    set(_LLVM_KNOWN_VERSIONS ${LLVM_ADDITIONAL_VERSIONS} "8" "7" "6.0" "5.0" "4.0" "3.8" "3.7" "3.6" "3.5" "3.4" "3.3" "3.2")

    # Select acceptable versions.
    foreach(version ${_LLVM_KNOWN_VERSIONS})

      if(NOT "${version}" VERSION_LESS "${LLVM_FIND_VERSION_MAJOR}.${LLVM_FIND_VERSION_MINOR}")
        find_program(LLVM_CONFIG "llvm-config-${version}")
        if(LLVM_CONFIG)
          break() # Found suitable version
        endif()
      else()
        break() # Lower version than requested
      endif()
    endforeach()
  endif()
endmacro()

if(LLVM_FIND_VERSION)
  find_program(LLVM_CONFIG "llvm-config-${LLVM_VERSION}")

  if(NOT LLVM_CONFIG) # LLVM_FIND_VERSION_EXACT or failed to find using previous search
    # Lets try to find the exact specified version
    find_program(LLVM_CONFIG "llvm-config-${LLVM_FIND_VERSION_MAJOR}.${LLVM_FIND_VERSION_MINOR}")

    if(NOT LLVM_CONFIG AND NOT LLVM_FIND_VERSION_EXACT)
      find_llvm_iteratively()
    endif()
  endif()
else()
  find_program(LLVM_CONFIG llvm-config)

  if(NOT LLVM_CONFIG)
    find_llvm_iteratively()
  endif()
endif()

if(LLVM_CONFIG)
  message(STATUS "llvm-config found at: ${LLVM_CONFIG}")
else()
  message(STATUS "Could NOT find llvm-config")
  set(LLVM_FOUND FALSE)
  return()
endif()

execute_process(COMMAND ${LLVM_CONFIG} --version
  OUTPUT_VARIABLE LLVM_VERSION
  OUTPUT_STRIP_TRAILING_WHITESPACE)

string(REGEX REPLACE "^([0-9]+)\\.([0-9]+).*" "\\1"
  LLVM_VERSION_MAJOR
  "${LLVM_VERSION}")

string(REGEX REPLACE "^([0-9]+)\\.([0-9]+).*" "\\2"
  LLVM_VERSION_MINOR
  "${LLVM_VERSION}")

# Version validation
if(LLVM_FIND_VERSION)
  if(LLVM_FIND_VERSION_EXACT)
    if(NOT ${LLVM_VERSION} VERSION_EQUAL "${LLVM_FIND_VERSION_MAJOR}.${LLVM_FIND_VERSION_MINOR}")
      message(FATAL_ERROR "Failed to find the specified version of LLVM")
    endif()
  elseif(${LLVM_VERSION} VERSION_LESS "${LLVM_FIND_VERSION_MAJOR}.${LLVM_FIND_VERSION_MINOR}")
    message(FATAL_ERROR "Failed to find a LLVM version equal or higher than ${LLVM_FIND_VERSION_MAJOR}.${LLVM_FIND_VERSION_MINOR}")
  endif()
endif()

execute_process(COMMAND ${LLVM_CONFIG} --includedir
  OUTPUT_VARIABLE LLVM_INCLUDE_DIRS
  OUTPUT_STRIP_TRAILING_WHITESPACE)

execute_process(COMMAND ${LLVM_CONFIG} --libdir
  OUTPUT_VARIABLE LLVM_LIBRARY_DIRS
  OUTPUT_STRIP_TRAILING_WHITESPACE)

execute_process(COMMAND ${LLVM_CONFIG} --cppflags
  OUTPUT_VARIABLE LLVM_CFLAGS
  OUTPUT_STRIP_TRAILING_WHITESPACE)

if(LLVM_CFLAGS MATCHES "\\-DNDEBUG")
  set(LLVM_WITH_NDEBUG 1)
else()
  set(LLVM_WITH_NDEBUG 0)
endif()

string(REPLACE "-DNDEBUG" ""
  LLVM_CFLAGS_NO_NDEBUG
  ${LLVM_CFLAGS})

find_library(LLVM_MODULE_LIBS LLVM-${LLVM_VERSION_MAJOR}.${LLVM_VERSION_MINOR} ${LLVM_LIBRARY_DIRS})
if(NOT LLVM_MODULE_LIBS)
  execute_process(COMMAND ${LLVM_CONFIG} --libs
    OUTPUT_VARIABLE LLVM_MODULE_LIBS
    OUTPUT_STRIP_TRAILING_WHITESPACE)
endif()

execute_process(COMMAND ${LLVM_CONFIG} --ldflags
  OUTPUT_VARIABLE LLVM_LDFLAGS
  OUTPUT_STRIP_TRAILING_WHITESPACE)

include(FindPackageHandleStandardArgs)
# handle the QUIETLY and REQUIRED arguments and set LLVM_FOUND to TRUE
# if all listed variables are TRUE
find_package_handle_standard_args(LLVM  DEFAULT_MSG
  LLVM_INCLUDE_DIRS
  LLVM_LIBRARY_DIRS
  LLVM_CFLAGS
  LLVM_LDFLAGS
  LLVM_MODULE_LIBS)

mark_as_advanced(LLVM_INCLUDE_DIRS
  LLVM_LIBRARY_DIRS
  LLVM_CFLAGS
  LLVM_LDFLAGS
  LLVM_MODULE_LIBS)
