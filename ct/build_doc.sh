#!/bin/bash

build_doc() {
  local module="$1"
  if [[ -d "../${module}" ]]; then
    echo "=== Starting doc for module ${module} ==="
    cd "../${module}" || exit 1
    echo "Current directory is ${PWD}"
    mkdir -p build && cd build || exit 1
    cmake ..
    make doc
    cd .. || exit 1
    echo "=== Completed doc for ${module}. ==="
  else
    echo "ERROR: an error occurred during building the doc." >&2
    exit 1
  fi
}

curr_folder="${PWD##*/}"
if [[ "${curr_folder}" != "ct" ]]; then
  echo "ERROR: run this script from the control-toolbox/ct directory." >&2
  exit 1
fi

build_doc ct_core
build_doc ct_optcon
build_doc ct_rbd
build_doc ct_models
build_doc ct_doc
