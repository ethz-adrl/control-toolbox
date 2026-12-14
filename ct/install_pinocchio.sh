#!/bin/bash
set -euo pipefail

PINOCCHIO_VERSION="${PINOCCHIO_VERSION:-v3.9.0}"
PINOCCHIO_PREFIX="${PINOCCHIO_PREFIX:-/opt/pinocchio}"

if [[ ${EUID:-$(id -u)} -ne 0 ]]; then
  SUDO="sudo"
else
  SUDO=""
fi

jobs="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)"
workdir="$(mktemp -d /tmp/ct_pinocchio_build.XXXXXX)"
trap 'rm -rf "${workdir}"' EXIT

if command -v apt-get >/dev/null 2>&1; then
  echo "Installing Pinocchio system prerequisites via apt-get..."
  ${SUDO} apt-get update
  ${SUDO} apt-get install -y --no-install-recommends \
    libeigen3-dev liburdfdom-dev libtinyxml2-dev libconsole-bridge-dev \
    libboost-filesystem-dev libboost-serialization-dev
fi

${SUDO} rm -rf "${PINOCCHIO_PREFIX}"

echo "Installing Pinocchio ${PINOCCHIO_VERSION} to ${PINOCCHIO_PREFIX}..."
git clone --depth 1 --branch "${PINOCCHIO_VERSION}" --recursive \
  https://github.com/stack-of-tasks/pinocchio.git "${workdir}/pinocchio"

cmake -S "${workdir}/pinocchio" -B "${workdir}/pinocchio/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${PINOCCHIO_PREFIX}" \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DENABLE_TEMPLATE_INSTANTIATION=OFF \
  -DBUILD_PYTHON_INTERFACE=OFF \
  -DBUILD_WITH_COLLISION_SUPPORT=OFF \
  -DBUILD_WITH_URDF_SUPPORT=ON \
  -DBUILD_TESTING=OFF
cmake --build "${workdir}/pinocchio/build" -j"${jobs}"
${SUDO} cmake --install "${workdir}/pinocchio/build"
