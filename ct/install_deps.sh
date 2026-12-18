#!/bin/bash
set -euo pipefail

# Usage:
#   ./install_deps.sh --minimal         # Core deps for ct::ct only (Eigen3 + CMake + C++20)
#   ./install_deps.sh [--full]          # Recommended deps (adds Clang, IPOPT, GTest, Python)
#   ./install_deps.sh --full --cppadcg  # Also builds optional CppAD + CppADCodeGen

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

if command -v apt-get >/dev/null 2>&1; then
  if [[ ${EUID:-$(id -u)} -ne 0 ]]; then
    SUDO="sudo"
  else
    SUDO=""
  fi

  ${SUDO:+${SUDO} env }DEBIAN_FRONTEND=noninteractive apt-get update
  ${SUDO:+${SUDO} env }DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    curl \
    git \
    libeigen3-dev

  if [[ "${MODE}" == "full" ]]; then
    ${SUDO:+${SUDO} env }DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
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
elif [[ "$(uname -s)" == "Darwin" ]] && command -v brew >/dev/null 2>&1; then
  if ! xcode-select -p >/dev/null 2>&1; then
    echo "Xcode Command Line Tools are required. Run: xcode-select --install" >&2
    exit 1
  fi
  brew install cmake curl eigen@3 git

  if [[ "${MODE}" == "full" ]]; then
    brew install googletest ipopt numpy pkgconf python
  fi
else
  echo "Unsupported environment: neither apt-get nor Homebrew found." >&2
  exit 1
fi

if [[ "${WITH_CPPADCG}" == "1" ]]; then
  "${SCRIPT_DIR}/install_cppadcg.sh"
fi
