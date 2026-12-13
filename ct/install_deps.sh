#!/bin/bash
set -euo pipefail

# Usage:
#   ./install_deps.sh --minimal   # Core deps for ct::ct only (no Boost/IPOPT/CppAD)
#   ./install_deps.sh [--full]    # All deps including legacy ct_core/ct_optcon solvers

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="full"
if [[ "${1:-}" == "--minimal" ]]; then
  MODE="minimal"
elif [[ "${1:-}" == "--full" || -z "${1:-}" ]]; then
  MODE="full"
else
  echo "Usage: $0 [--minimal|--full]" >&2
  exit 1
fi

if [[ ${EUID:-$(id -u)} -ne 0 ]]; then
  SUDO="sudo"
else
  SUDO=""
fi

DEBIAN_FRONTEND=noninteractive ${SUDO} apt-get update
DEBIAN_FRONTEND=noninteractive ${SUDO} apt-get install -y \
  build-essential \
  cmake \
  git \
  libeigen3-dev

if [[ "${MODE}" == "full" ]]; then
  DEBIAN_FRONTEND=noninteractive ${SUDO} apt-get install -y \
    clang \
    coinor-libipopt-dev \
    libboost-dev \
    liblapack-dev \
    libomp-dev \
    python3 \
    python3-dev \
    python3-numpy
  "${SCRIPT_DIR}/install_cppadcg.sh"
fi
