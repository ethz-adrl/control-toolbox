option(USE_CLANG "Use Clang instead of GCC" OFF)
option(USE_INTEL "Use Intel ICC compiler" OFF)
option(BUILD_EXAMPLES "Build Control Toolbox examples" OFF)

if(USE_CLANG AND USE_INTEL)
  message(FATAL_ERROR "Please choose either USE_INTEL or USE_CLANG, not both.")
endif()

set(CLANG_C_COMPILER "/usr/bin/clang" CACHE STRING "Path to Clang C compiler")
set(CLANG_CXX_COMPILER "/usr/bin/clang++" CACHE STRING "Path to Clang C++ compiler")
set(INTEL_C_COMPILER "/opt/intel/bin/icc" CACHE STRING "Path to Intel C compiler")
set(INTEL_CXX_COMPILER "/opt/intel/bin/icpc" CACHE STRING "Path to Intel C++ compiler")

if(USE_CLANG)
  message(STATUS "Using Clang: ${CLANG_C_COMPILER}, ${CLANG_CXX_COMPILER}")
  set(CMAKE_C_COMPILER "${CLANG_C_COMPILER}")
  set(CMAKE_CXX_COMPILER "${CLANG_CXX_COMPILER}")
endif()

if(USE_INTEL)
  message(STATUS "Using Intel compiler: ${INTEL_C_COMPILER}, ${INTEL_CXX_COMPILER}")
  set(CMAKE_C_COMPILER "${INTEL_C_COMPILER}")
  set(CMAKE_CXX_COMPILER "${INTEL_CXX_COMPILER}")
endif()
