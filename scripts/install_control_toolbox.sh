#!/usr/bin/env bash
set -euo pipefail

# Installs ct_core and ct_optcon from the ETH control-toolbox.
# The repository is not listed in dependencies.repos because its other packages
# (ct_rbd, ct_models, ...) need kindr and catkin, which are not available in ROS 2 Humble.

echo "Installing control-toolbox (ct_core, ct_optcon) from pinned commit..."

# ---- Config ----
CT_COMMIT="7d36e42ff665c9f4b6c5f3e4ddce04a0ab41628a" # Head of branch v3.0.2
CT_DIR="/tmp/control-toolbox-src"
INSTALL_PREFIX="/usr/local"

# ---- System deps ----
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends \
  git \
  cmake \
  build-essential \
  liblapack-dev \
  libeigen3-dev \
  libboost-dev

# ---- Clone + checkout ----
rm -rf "${CT_DIR}"
git clone https://github.com/ethz-adrl/control-toolbox.git "${CT_DIR}"
git -C "${CT_DIR}" checkout "${CT_COMMIT}"

# ---- Build + install (ct_optcon depends on ct_core) ----
for package in ct_core ct_optcon; do
  cmake -S "${CT_DIR}/${package}" -B "${CT_DIR}/build/${package}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -DCMAKE_PREFIX_PATH="${INSTALL_PREFIX}"
  cmake --build "${CT_DIR}/build/${package}" -j"$(nproc)"
  sudo cmake --install "${CT_DIR}/build/${package}"
done
sudo ldconfig

echo "control-toolbox installed from source."
