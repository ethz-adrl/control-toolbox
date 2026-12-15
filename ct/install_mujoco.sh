#!/bin/bash
set -euo pipefail

MUJOCO_VERSION="${MUJOCO_VERSION:-3.5.0}"
MUJOCO_PREFIX="${MUJOCO_PREFIX:-/opt/mujoco}"

if [[ ${EUID:-$(id -u)} -eq 0 ]]; then
  SUDO=""
else
  check_dir="${MUJOCO_PREFIX}"
  while [[ ! -e "${check_dir}" && "${check_dir}" != "/" ]]; do
    check_dir="$(dirname "${check_dir}")"
  done
  if [[ -w "${check_dir}" ]]; then
    SUDO=""
  else
    SUDO="sudo"
  fi
fi

workdir="$(mktemp -d /tmp/ct_mujoco_dl.XXXXXX)"
mntdir=""
cleanup() {
  if [[ -n "${mntdir}" ]]; then
    hdiutil detach "${mntdir}" >/dev/null 2>&1 || true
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
  ${SUDO} rm -rf "${MUJOCO_PREFIX}"
  ${SUDO} mkdir -p "${MUJOCO_PREFIX}/lib" "${MUJOCO_PREFIX}/include"
  ${SUDO} cp -R "${mntdir}/mujoco.framework" "${MUJOCO_PREFIX}/lib/mujoco.framework"
  ${SUDO} ln -sfn "../lib/mujoco.framework/Headers" "${MUJOCO_PREFIX}/include/mujoco"
  hdiutil detach "${mntdir}" >/dev/null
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
${SUDO} rm -rf "${MUJOCO_PREFIX}"
${SUDO} mkdir -p "${MUJOCO_PREFIX}"
${SUDO} tar -xzf "${workdir}/mujoco.tar.gz" --strip-components=1 -C "${MUJOCO_PREFIX}"
