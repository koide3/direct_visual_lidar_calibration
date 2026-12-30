#!/bin/bash
# Download the ROS 2 Livox example (2.2 GB) and extract it to DIR/livox.
# Data: "LiDAR-camera calibration dataset", Kenji Koide, https://doi.org/10.5281/zenodo.7780490, CC BY 4.0.
# Usage: get_data.sh DIR
set -euo pipefail
dir=${1:?usage: get_data.sh DIR}
mkdir -p "$dir"
cd "$dir"
if [ ! -d livox ]; then
  curl -L -C - --retry 5 -o livox.tar.gz https://zenodo.org/records/7780490/files/livox.tar.gz
  echo "d06951014b28da1afa001db93153909d  livox.tar.gz" | md5sum -c
  tar xzf livox.tar.gz
fi
ls livox
