#!/bin/bash

clean_module() {
  local module="$1"
  if [[ -d "../${module}" ]]; then
    echo "Now cleaning module ${module}..."
    cd "../${module}" || exit 1
    mkdir -p build && cd build || exit 1
    rm -rf ./*
    cd .. || exit 1
  else
    echo "ERROR: an error occurred during cleaning. Try cleaning manually." >&2
    exit 1
  fi
}

curr_folder="${PWD##*/}"
if [[ "${curr_folder}" != "ct" ]]; then
  echo "ERROR: run this script from the control-toolbox/ct directory." >&2
  exit 1
fi

clean_module ct_core
clean_module ct_optcon
clean_module ct_rbd
clean_module ct_models
clean_module ct_doc
