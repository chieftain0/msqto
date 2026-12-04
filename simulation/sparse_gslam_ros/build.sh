#!/usr/bin/env bash
# Build the original sparse-gslam (ROS 1 Noetic) image. Run from anywhere; 30-60 min the
# first time, seconds afterwards (Docker caches each step).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
jobs="${JOBS:-$(nproc)}"
docker build --build-arg JOBS="$jobs" -t msqto/sparse-gslam:c772618 "$here"
echo
echo "Built msqto/sparse-gslam:c772618. Check it with:"
echo "  docker run --rm msqto/sparse-gslam:c772618 bash -lc 'ls /opt/sparse-gslam/devel/lib/sparse_gslam'"
