# Import interface compile definitions from ext_target as CMake options.
function(importInterfaceCompileDefinitionsAsOptions ext_target)
  get_property(_if_compile_defs TARGET ${ext_target}
    PROPERTY INTERFACE_COMPILE_DEFINITIONS)
  foreach(def IN LISTS _if_compile_defs)
    set(${def} ON PARENT_SCOPE)
    message(STATUS "Importing compile definition ${def} as option.")
  endforeach()
endfunction()

# Apply internal warning flags only to Control Toolbox build targets
# (examples, tests, compiled libraries) so consumer targets stay unaffected.
function(ct_apply_internal_compile_options target_name)
  if(TARGET ${target_name})
    target_compile_options(${target_name} PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wno-unknown-pragmas>
    )
  endif()
endfunction()
