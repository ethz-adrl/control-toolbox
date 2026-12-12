#!/bin/bash

build_module() {
  local module="$1"
  shift
  local -a build_flags=("$@")

  if [[ -d "../${module}" ]]; then
    echo "=== Starting module ${module} ==="
    cd "../${module}" || exit 1
    echo "Current directory is ${PWD}"

    mkdir -p build && cd build || exit 1
    echo "Building with the following flags..."
    printf %s
 "${build_flags[@]}"

    cmake .. "${build_flags[@]}" || {
      echo "cmake failed" >&2
      exit 1
    }
    make -j8 || {
      echo "make failed" >&2
      exit 1
    }
    sudo make install >/dev/null
    cd .. || exit 1
  else
    echo "ERROR: module ../${module} not found." >&2
    exit 1
  fi
}

curr_folder="${PWD##*/}"
if [[ "${curr_folder}" != "ct" ]]; then
  echo "ERROR: run this script from the control-toolbox/ct directory." >&2
  exit 1
fi

if [[ $# -eq 0 ]]; then
  echo "No build flags supplied, using -DCMAKE_BUILD_TYPE=Release"
  build_flags=("-DCMAKE_BUILD_TYPE=Release")
else
  build_flags=("$@")
fi

build_module ct_core "${build_flags[@]}"
build_module ct_optcon "${build_flags[@]}"
build_module ct_rbd "${build_flags[@]}"
build_module ct_models "${build_flags[@]}"
