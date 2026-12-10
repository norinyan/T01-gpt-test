#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname "$0")/.."

source /opt/ros/humble/setup.bash
set -u

colcon --log-base .release/log build \
  --base-paths src \
  --build-base .release/build \
  --install-base .release/install \
  "$@" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
