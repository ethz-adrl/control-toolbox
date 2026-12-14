#!/bin/bash
set -euo pipefail

MUJOCO_VERSION="${MUJOCO_VERSION:-3.5.0}"
MUJOCO_PREFIX="${MUJOCO_PREFIX:-/opt/mujoco}"

if [[ ${EUID:-$(id -u)} -ne 0 ]]; then
  SUDO="sudo"
else
  SUDO=""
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
workdir="$(mktemp -d /tmp/ct_mujoco_dl.XXXXXX)"
trap 'rm -rf "${workdir}"' EXIT

echo "Installing MuJoCo ${MUJOCO_VERSION} (${mj_arch}) to ${MUJOCO_PREFIX}..."
curl -fsSL "${url}" -o "${workdir}/mujoco.tar.gz"
${SUDO} rm -rf "${MUJOCO_PREFIX}"
${SUDO} mkdir -p "${MUJOCO_PREFIX}"
${SUDO} tar -xzf "${workdir}/mujoco.tar.gz" --strip-components=1 -C "${MUJOCO_PREFIX}"
