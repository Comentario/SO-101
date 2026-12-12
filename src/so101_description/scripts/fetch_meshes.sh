#!/usr/bin/env bash
# Download the SO-101 meshes from TheRobotStudio/SO-ARM100 (pinned commit, Apache-2.0) into ../meshes
# and check them against meshes.sha256. Run once after cloning, then `colcon build`.
set -euo pipefail
COMMIT=141aea7bcac2744d92998e30268c413202a56f96
BASE="https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/$COMMIT/Simulation/SO101/assets"
cd "$(dirname "$0")"
mkdir -p ../meshes
while read -r _ name; do
  [ -f "../meshes/$name" ] || curl -fsSL "$BASE/$name" -o "../meshes/$name"
done < meshes.sha256
(cd ../meshes && sha256sum -c ../scripts/meshes.sha256 --quiet) && echo "meshes OK"
