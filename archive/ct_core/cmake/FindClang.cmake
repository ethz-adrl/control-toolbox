
unset(CLANG_INCLUDE_DIRS CACHE)
unset(CLANG_LIBS CACHE)

if(NOT LLVM_INCLUDE_DIRS OR NOT LLVM_LIBRARY_DIRS)
  set(CLANG_FOUND FALSE)
  message(STATUS "No LLVM and Clang support, requires LLVM")
  return()
endif()

macro(findClangStaticLib _libname_)
  unset(CLANG_${_libname_}_LIB CACHE)
  if(LLVM_LIBRARY_DIRS)
    find_library(CLANG_${_libname_}_LIB ${_libname_} PATH ${LLVM_LIBRARY_DIRS})
  else()
    find_library(CLANG_${_libname_}_LIB ${_libname_} ${LLVM_LIBRARY_DIRS} ${CLANG_LIBRARY_DIRS})
  endif()

  mark_as_advanced(CLANG_${_libname_}_LIB)
  if(CLANG_${_libname_}_LIB)
    set(CLANG_LIBS ${CLANG_LIBS} ${CLANG_${_libname_}_LIB})
  endif()
endmacro()

findclangstaticlib(clang NAMES clang libclang)

# Clang shared library provides just the limited C interface, so it
# can not be used.  We look for the static libraries.
set(CLANG_LIBNAMES clangCodeGen clangFrontendTool clangFrontend clangDriver clangSerialization clangTooling
  clangParse clangSema clangChecker clangRewrite clangRewriteFrontend
  clangStaticAnalyzerFrontend clangStaticAnalyzerCheckers
  clangStaticAnalyzerCore clangAnalysis clangARCMigrate clangEdit clangAST clangASTMatchers clangLex
  clangBasic clangRewriteCore)

foreach(LIBNAME ${CLANG_LIBNAMES})
  findclangstaticlib(${LIBNAME})
endforeach()

unset(CLANG_INCLUDE_DIRS CACHE)
find_path(CLANG_INCLUDE_DIRS clang/Basic/Version.h HINTS ${LLVM_INCLUDE_DIRS})

include(FindPackageHandleStandardArgs)
# handle the QUIETLY and REQUIRED arguments and set CLANG_FOUND to TRUE
# if all listed variables are TRUE
find_package_handle_standard_args(Clang  DEFAULT_MSG
  CLANG_INCLUDE_DIRS
  CLANG_LIBS)

mark_as_advanced(CLANG_INCLUDE_DIRS CLANG_LIBS)
