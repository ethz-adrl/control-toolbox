#!/bin/bash
set -euo pipefail

# Usage:
#   ./install_deps.sh --minimal         # Core deps for ct::ct only (Eigen3 + CMake + C++20)
#   ./install_deps.sh [--full]          # Recommended deps (adds Clang, IPOPT, GTest, Python)
#   ./install_deps.sh --full --cppadcg  # Also builds CppAD + CppADCodeGen (for archived legacy builds)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="full"
WITH_CPPADCG=0

for arg in "$@"; do
  case "${arg}" in
    --minimal) MODE="minimal" ;;
    --full) MODE="full" ;;
    --cppadcg) WITH_CPPADCG=1 ;;
    -h|--help)
      echo "Usage: $0 [--minimal|--full] [--cppadcg]"
      exit 0
      ;;
    *)
      echo "Unknown option: ${arg}" >&2
      echo "Usage: $0 [--minimal|--full] [--cppadcg]" >&2
      exit 1
      ;;
  esac
done

if [[ ${EUID:-$(id -u)} -ne 0 ]]; then
  SUDO="sudo"
else
  SUDO=""
fi

DEBIAN_FRONTEND=noninteractive ${SUDO} apt-get update
DEBIAN_FRONTEND=noninteractive ${SUDO} apt-get install -y --no-install-recommends \
  build-essential \
  cmake \
  curl \
  git \
  libeigen3-dev

if [[ "${MODE}" == "full" ]]; then
  DEBIAN_FRONTEND=noninteractive ${SUDO} apt-get install -y --no-install-recommends \
    clang \
    coinor-libipopt-dev \
    libgtest-dev \
    liblapack-dev \
    libomp-dev \
    pkg-config \
    python3 \
    python3-dev \
    python3-numpy \
    python3-pip \
    python3-venv
fi

if [[ "${WITH_CPPADCG}" == "1" ]]; then
  "${SCRIPT_DIR}/install_cppadcg.sh"
fi
