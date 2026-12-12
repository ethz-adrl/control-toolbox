#!/bin/bash

uninstall_module() {
  local module="$1"
  if [[ -d "../${module}" ]]; then
    echo "Now uninstalling module ${module}..."
    cd "../${module}" || exit 1
    mkdir -p build && cd build || exit 1
    sudo make uninstall
    cd .. || exit 1
  else
    echo "ERROR: an error occurred during uninstalling." >&2
    exit 1
  fi
}

curr_folder="${PWD##*/}"
if [[ "${curr_folder}" != "ct" ]]; then
  echo "ERROR: run this script from the control-toolbox/ct directory." >&2
  exit 1
fi

uninstall_module ct_doc
uninstall_module ct_models
uninstall_module ct_rbd
uninstall_module ct_optcon
uninstall_module ct_core
