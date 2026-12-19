option(CT_STRICT_WARNINGS "Enable Google-grade strict warnings (-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast -Wdouble-promotion -Woverloaded-virtual -Wnon-virtual-dtor -Wcast-qual -Wformat=2 -Wundef -Wimplicit-fallthrough -Wextra-semi -Wswitch-enum -Werror) on ct::ct targets" ON)
option(CT_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

function(importInterfaceCompileDefinitionsAsOptions ext_target)
  get_property(_if_compile_defs TARGET ${ext_target}
    PROPERTY INTERFACE_COMPILE_DEFINITIONS)
  foreach(def IN LISTS _if_compile_defs)
    set(${def} ON PARENT_SCOPE)
    message(STATUS "Importing compile definition ${def} as option.")
  endforeach()
endfunction()

function(ct_apply_sanitizer_options target_name)
  if(CT_ENABLE_SANITIZERS AND TARGET ${target_name})
    target_compile_options(${target_name} PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all>
    )
    target_link_options(${target_name} PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-fsanitize=address,undefined>
    )
  endif()
endfunction()

# Internal targets with relaxed warning set when CT_STRICT_WARNINGS is OFF.
function(ct_apply_internal_compile_options target_name)
  if(TARGET ${target_name})
    target_compile_options(${target_name} PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wno-unknown-pragmas>
    )
    ct_apply_sanitizer_options(${target_name})
  endif()
endfunction()

# Modern ct::ct targets: strict zero-warning enforcement.
function(ct_apply_strict_compile_options target_name)
  if(TARGET ${target_name})
    target_compile_options(${target_name} PRIVATE
      $<$<AND:$<CONFIG:Release>,$<CXX_COMPILER_ID:GNU,Clang,AppleClang>>:-O3>
    )
    if(CT_STRICT_WARNINGS)
      target_compile_options(${target_name} PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast -Wdouble-promotion -Woverloaded-virtual -Wnon-virtual-dtor -Wcast-qual -Wformat=2 -Wundef -Wimplicit-fallthrough -Wextra-semi -Wswitch-enum -Werror -Wno-unknown-pragmas>
      )
    else()
      ct_apply_internal_compile_options(${target_name})
    endif()
    ct_apply_sanitizer_options(${target_name})
  endif()
endfunction()
