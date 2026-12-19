#!/bin/bash
set -euo pipefail

MUJOCO_VERSION="${MUJOCO_VERSION:-3.5.0}"
MUJOCO_PREFIX="${MUJOCO_PREFIX:-/opt/mujoco}"

needs_sudo_for_path() {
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

if needs_sudo_for_path "${MUJOCO_PREFIX}"; then
  SUDO="sudo"
else
  SUDO=""
fi

prepare_clean_prefix() {
  local prefix="$1"
  case "${prefix}" in
    ""|"/"|"/usr"|"/usr/local"|"/opt"|"/opt/homebrew"|"/home")
      echo "Refusing to wipe shared system prefix '${prefix}'; use a dedicated prefix like /opt/mujoco." >&2
      exit 1
      ;;
  esac
  if [[ -d "${prefix}" ]]; then
    # Clear contents in-place so pre-owned mount/CI dirs (e.g. /opt/mujoco) keep
    # their directory ownership and do not require write access on /opt itself.
    find "${prefix}" -mindepth 1 -maxdepth 1 -exec ${SUDO} rm -rf {} +
  else
    ${SUDO} mkdir -p "${prefix}"
  fi
}

workdir="$(mktemp -d /tmp/ct_mujoco_dl.XXXXXX)"
mntdir=""
cleanup() {
  if [[ -n "${mntdir}" ]]; then
    hdiutil detach "${mntdir}" >/dev/null 2>&1 || hdiutil detach -force "${mntdir}" >/dev/null 2>&1 || true
  fi
  rm -rf "${workdir}"
}
trap cleanup EXIT

os="$(uname -s)"
if [[ "${os}" == "Darwin" ]]; then
  url="https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-macos-universal2.dmg"
  echo "Installing MuJoCo ${MUJOCO_VERSION} (macos-universal2) to ${MUJOCO_PREFIX}..."
  curl -fsSL "${url}" -o "${workdir}/mujoco.dmg"
  mntdir="${workdir}/mnt"
  mkdir -p "${mntdir}"
  hdiutil attach -nobrowse -readonly -mountpoint "${mntdir}" "${workdir}/mujoco.dmg" >/dev/null
  prepare_clean_prefix "${MUJOCO_PREFIX}"
  ${SUDO} mkdir -p "${MUJOCO_PREFIX}/lib" "${MUJOCO_PREFIX}/include"
  ${SUDO} cp -R "${mntdir}/mujoco.framework" "${MUJOCO_PREFIX}/lib/mujoco.framework"
  ${SUDO} ln -sfn "../lib/mujoco.framework/Headers" "${MUJOCO_PREFIX}/include/mujoco"
  hdiutil detach "${mntdir}" >/dev/null 2>&1 || hdiutil detach -force "${mntdir}" >/dev/null 2>&1 || true
  mntdir=""
  exit 0
fi

arch="$(uname -m)"
case "${arch}" in
  x86_64|amd64) mj_arch="x86_64" ;;
  aarch64|arm64) mj_arch="aarch64" ;;
  *)
    echo "Unsupported architecture for prebuilt MuJoCo tarball: ${arch}" >&2
    exit 1
    ;;
esac

url="https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-${mj_arch}.tar.gz"
echo "Installing MuJoCo ${MUJOCO_VERSION} (${mj_arch}) to ${MUJOCO_PREFIX}..."
curl -fsSL "${url}" -o "${workdir}/mujoco.tar.gz"
prepare_clean_prefix "${MUJOCO_PREFIX}"
${SUDO} tar -xzf "${workdir}/mujoco.tar.gz" --strip-components=1 -C "${MUJOCO_PREFIX}"
