#!/usr/bin/env bash
#
# Start the VRX dev container with Docker Compose: interactive shell with this
# workspace, your home, GPU (NVIDIA if usable, else iGPU) and X11.
#
# Usage (from anywhere):
#   ./run_docker.bash                  # interactive bash in the container
#   ./run_docker.bash <cmd...>         # run a command instead, e.g.
#   ./run_docker.bash bash -c 'source install/setup.bash && ros2 launch vrx_bringup blueboat.launch.xml'
#
# Build the image first with ./build_docker.bash. Wraps
# src/vrx/docker/run_compose.bash.
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN="${WS}/src/vrx/docker/run_compose.bash"

[ -f "${RUN}" ] || { echo "Err: ${RUN} not found. Is the vrx repo checked out in src/vrx?" >&2; exit 1; }

# The image must exist; compose would otherwise try to pull it and fail.
if ! docker image inspect vrx_dev:lyrical >/dev/null 2>&1; then
  echo "Err: image vrx_dev:lyrical not found. Build it first: ${WS}/build_docker.bash" >&2
  exit 1
fi

# run_compose.bash needs Compose v2 with 'run --remove-orphans'. An old plugin
# in ~/.docker/cli-plugins can shadow the system one (seen with v2.3.3).
if ! docker compose run --help 2>/dev/null | grep -q -- '--remove-orphans'; then
  echo "Err: 'docker compose' ($(docker compose version --short 2>/dev/null || echo missing)) is too old." >&2
  echo "     Check for a stale ~/.docker/cli-plugins/docker-compose shadowing the system plugin." >&2
  exit 1
fi

cd "${WS}"
exec bash "${RUN}" "$@"
