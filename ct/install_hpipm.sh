#!/bin/bash
set -euo pipefail

BLASFEO_VERSION="${BLASFEO_VERSION:-0.1.4.3}"
HPIPM_VERSION="${HPIPM_VERSION:-0.1.4}"
BLASFEO_PREFIX="${BLASFEO_PREFIX:-/opt/blasfeo}"
HPIPM_PREFIX="${HPIPM_PREFIX:-/opt/hpipm}"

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

prepare_clean_prefix() {
  local prefix="$1"
  local sudo_cmd="$2"
  case "${prefix}" in
    ""|"/"|"/usr"|"/usr/local"|"/opt"|"/opt/homebrew"|"/home")
      echo "Refusing to wipe shared system prefix '${prefix}'; use a dedicated prefix like /opt/hpipm." >&2
      exit 1
      ;;
  esac
  if [[ -d "${prefix}" ]]; then
    find "${prefix}" -mindepth 1 -maxdepth 1 -exec ${sudo_cmd} rm -rf {} +
  else
    ${sudo_cmd} mkdir -p "${prefix}"
  fi
}

BLASFEO_SUDO=""
HPIPM_SUDO=""
if sudo_for_path "${BLASFEO_PREFIX}"; then BLASFEO_SUDO="sudo"; fi
if sudo_for_path "${HPIPM_PREFIX}"; then HPIPM_SUDO="sudo"; fi

arch="$(uname -m)"
if [[ -z "${BLASFEO_TARGET:-}" ]]; then
  case "${arch}" in
    x86_64|amd64) BLASFEO_TARGET="X64_INTEL_HASWELL" ;;
    aarch64|arm64) BLASFEO_TARGET="ARMV8A_ARM_CORTEX_A57" ;;
    *) BLASFEO_TARGET="GENERIC" ;;
  esac
fi

if [[ -z "${HPIPM_TARGET:-}" ]]; then
  case "${arch}" in
    x86_64|amd64) HPIPM_TARGET="AVX" ;;
    *) HPIPM_TARGET="GENERIC" ;;
  esac
fi

jobs="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)"
workdir="$(mktemp -d /tmp/ct_hpipm_build.XXXXXX)"
trap 'rm -rf "${workdir}"' EXIT

prepare_clean_prefix "${BLASFEO_PREFIX}" "${BLASFEO_SUDO}"
prepare_clean_prefix "${HPIPM_PREFIX}" "${HPIPM_SUDO}"

echo "Installing BLASFEO ${BLASFEO_VERSION} (TARGET=${BLASFEO_TARGET}) to ${BLASFEO_PREFIX}..."
git clone --depth 1 --branch "${BLASFEO_VERSION}" https://github.com/giaf/blasfeo.git "${workdir}/blasfeo"
cmake -S "${workdir}/blasfeo" -B "${workdir}/blasfeo/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${BLASFEO_PREFIX}" \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DTARGET="${BLASFEO_TARGET}"
cmake --build "${workdir}/blasfeo/build" -j"${jobs}"
${BLASFEO_SUDO} cmake --install "${workdir}/blasfeo/build"

echo "Installing HPIPM ${HPIPM_VERSION} (TARGET=${HPIPM_TARGET}) to ${HPIPM_PREFIX}..."
git clone --depth 1 --branch "${HPIPM_VERSION}" https://github.com/giaf/hpipm.git "${workdir}/hpipm"
cmake -S "${workdir}/hpipm" -B "${workdir}/hpipm/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${HPIPM_PREFIX}" \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DTARGET="${HPIPM_TARGET}" \
  -DHPIPM_TESTING=OFF \
  -DBLASFEO_PATH="${BLASFEO_PREFIX}"
cmake --build "${workdir}/hpipm/build" -j"${jobs}"
${HPIPM_SUDO} cmake --install "${workdir}/hpipm/build"
