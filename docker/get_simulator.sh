#!/usr/bin/env bash
# Download the authors' AirSim scene (Zenodo 15004895, CC BY 4.0, 0.19 GB) into a folder.
set -euo pipefail
dest="${1:?usage: get_simulator.sh <folder>}"
mkdir -p "${dest}"
curl -fL -C - --retry 10 -o "${dest}/Obstacles.zip" \
  https://zenodo.org/records/15004895/files/Obstacles.zip
echo "4005f473ae315f8e0de3c1be1100254f  ${dest}/Obstacles.zip" | md5sum -c -
unzip -q -n "${dest}/Obstacles.zip" -d "${dest}"
