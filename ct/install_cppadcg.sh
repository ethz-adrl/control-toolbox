#!/bin/bash
set -euo pipefail

CPPAD_VERSION="${CPPAD_VERSION:-20260000.0}"
CPPADCG_VERSION="${CPPADCG_VERSION:-v2.5.0}"
INSTALL_PREFIX="${INSTALL_PREFIX:-/usr/local}"
INSTALL_LLVM="${INSTALL_LLVM:-0}"

if [[ ${EUID:-$(id -u)} -ne 0 ]]; then
  SUDO_SYS="sudo"
else
  SUDO_SYS=""
fi

sudo_for_path() {
  local target="$1"
  if [[ ${EUID:-$(id -u)} -eq 0 ]]; then
    return 1
  fi
  if [[ -e "${target}" ]]; then
    [[ ! -w "${target}" ]]
    return
  fi
  local p
  p="$(dirname "${target}")"
  while [[ ! -e "${p}" && "${p}" != "/" ]]; do
    p="$(dirname "${p}")"
  done
  [[ ! -w "${p}" ]]
}

if sudo_for_path "${INSTALL_PREFIX}"; then
  SUDO_PREFIX="sudo"
else
  SUDO_PREFIX=""
fi

cmake_prefix_list="${INSTALL_PREFIX}${CMAKE_PREFIX_PATH:+;${CMAKE_PREFIX_PATH}}"
if [[ "$(uname -s)" == "Darwin" ]] && command -v brew >/dev/null 2>&1; then
  brew install cmake eigen@3 git
  cmake_prefix_list="$(brew --prefix eigen@3);$(brew --prefix);${cmake_prefix_list}"
  if [[ "${INSTALL_LLVM}" == "1" ]]; then
    brew install llvm
    cmake_prefix_list="$(brew --prefix llvm);${cmake_prefix_list}"
  fi
elif [[ "${INSTALL_LLVM}" == "1" ]] && command -v apt-get >/dev/null 2>&1; then
  ${SUDO_SYS:+${SUDO_SYS} env }DEBIAN_FRONTEND=noninteractive apt-get update
  ${SUDO_SYS:+${SUDO_SYS} env }DEBIAN_FRONTEND=noninteractive apt-get install -y llvm
fi

jobs="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)"
workdir="$(mktemp -d /tmp/ct_cppadcg_build.XXXXXX)"
trap 'rm -rf "${workdir}"' EXIT

${SUDO_PREFIX} rm -rf "${INSTALL_PREFIX}/include/cppad" \
  "${INSTALL_PREFIX}/include/cppadcg" \
  "${INSTALL_PREFIX}/lib"/libcppad_lib* \
  "${INSTALL_PREFIX}/lib/pkgconfig/cppad.pc" \
  "${INSTALL_PREFIX}/share/pkgconfig/cppad.pc" \
  "${INSTALL_PREFIX}/share/pkgconfig/cppadcg.pc" \
  "${INSTALL_PREFIX}/share/cppadcg"

echo "Installing CppAD ${CPPAD_VERSION} to ${INSTALL_PREFIX}..."
git clone --depth 1 --branch "${CPPAD_VERSION}" https://github.com/coin-or/CppAD.git "${workdir}/cppad"
cmake -S "${workdir}/cppad" -B "${workdir}/cppad/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="${cmake_prefix_list}" \
  -Dcppad_prefix="${INSTALL_PREFIX}" \
  -Dinclude_cppad_eigen=YES \
  -Dcppad_cxx_flags="-std=c++20"
cmake --build "${workdir}/cppad/build" --target cppad_lib -j"${jobs}"
${SUDO_PREFIX} cmake --install "${workdir}/cppad/build"
if command -v ldconfig >/dev/null 2>&1; then
  ${SUDO_SYS} ldconfig
fi

echo "Installing CppADCodeGen ${CPPADCG_VERSION} to ${INSTALL_PREFIX}..."
git clone --depth 1 --branch "${CPPADCG_VERSION}" https://github.com/joaoleal/CppADCodeGen.git "${workdir}/cppadcg"
cmake -S "${workdir}/cppadcg" -B "${workdir}/cppadcg/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
  -DCMAKE_PREFIX_PATH="${cmake_prefix_list}" \
  -DCPPAD_INCLUDE_DIRS="${INSTALL_PREFIX}/include" \
  -DGOOGLETEST_GIT=OFF \
  -DENABLE_THREAD_POOL=OFF
cmake --build "${workdir}/cppadcg/build" -j"${jobs}"
${SUDO_PREFIX} cmake --install "${workdir}/cppadcg/build"
