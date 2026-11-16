#!/usr/bin/env bash
#
# Build the VRX dev image (ROS 2 Lyrical + Gazebo Jetty) as vrx_dev:lyrical,
# the tag run_docker.bash / docker/compose.yaml expect.
#
# Usage (from anywhere):
#   ./build_docker.bash            # vrx_dev:lyrical
#   ./build_docker.bash <tag>      # vrx_dev:<tag>
#
# Wraps src/vrx/docker/build.bash, which also keeps a timestamped tag
# (vrx_dev:YYYY_MM_DD_HHMM) of every build.
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOCKER_DIR="${WS}/src/vrx/docker"
case "${1:-}" in
  -h|--help) sed -n '2,11p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  -*) echo "Err: unknown option $1 (see --help)" >&2; exit 1 ;;
esac
TAG="${1:-lyrical}"

if [ ! -f "${DOCKER_DIR}/Dockerfile" ]; then
  echo "Err: no Dockerfile in ${DOCKER_DIR}. Is the vrx repo checked out in src/vrx?" >&2
  exit 1
fi
command -v docker >/dev/null || { echo "Err: docker is not installed." >&2; exit 1; }

exec bash "${DOCKER_DIR}/build.bash" "${DOCKER_DIR}" "${TAG}"
