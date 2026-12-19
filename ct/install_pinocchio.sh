#!/bin/bash
set -euo pipefail

PINOCCHIO_VERSION="${PINOCCHIO_VERSION:-v3.9.0}"
PINOCCHIO_PREFIX="${PINOCCHIO_PREFIX:-/opt/pinocchio}"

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

if sudo_for_path "${PINOCCHIO_PREFIX}"; then
  SUDO_PREFIX="sudo"
else
  SUDO_PREFIX=""
fi

jobs="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)"
workdir="$(mktemp -d /tmp/ct_pinocchio_build.XXXXXX)"
trap 'rm -rf "${workdir}"' EXIT

cmake_extra_args=()
if command -v apt-get >/dev/null 2>&1; then
  echo "Installing Pinocchio system prerequisites via apt-get..."
  ${SUDO_SYS} apt-get update
  ${SUDO_SYS} apt-get install -y --no-install-recommends \
    libeigen3-dev liburdfdom-dev libtinyxml2-dev libconsole-bridge-dev \
    libboost-filesystem-dev libboost-serialization-dev
elif [[ "$(uname -s)" == "Darwin" ]] && command -v brew >/dev/null 2>&1; then
  echo "Installing Pinocchio system prerequisites via Homebrew..."
  brew install cmake eigen@3 urdfdom tinyxml2 console_bridge boost
  cmake_extra_args+=(
    "-DCMAKE_PREFIX_PATH=$(brew --prefix eigen@3);$(brew --prefix)${CMAKE_PREFIX_PATH:+;${CMAKE_PREFIX_PATH}}"
  )
fi

case "${PINOCCHIO_PREFIX}" in
  ""|"/"|"/usr"|"/usr/local"|"/opt"|"/opt/homebrew"|"/home")
    echo "Refusing to wipe shared system prefix '${PINOCCHIO_PREFIX}'; use a dedicated prefix like /opt/pinocchio." >&2
    exit 1
    ;;
esac

if [[ -d "${PINOCCHIO_PREFIX}" ]]; then
  find "${PINOCCHIO_PREFIX}" -mindepth 1 -maxdepth 1 -exec ${SUDO_PREFIX} rm -rf {} +
else
  ${SUDO_PREFIX} mkdir -p "${PINOCCHIO_PREFIX}"
fi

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
  -DBUILD_EXAMPLES=OFF \
  -DBUILD_TESTING=OFF \
  ${cmake_extra_args[@]+"${cmake_extra_args[@]}"}
cmake --build "${workdir}/pinocchio/build" -j"${jobs}"
${SUDO_PREFIX} cmake --install "${workdir}/pinocchio/build"
