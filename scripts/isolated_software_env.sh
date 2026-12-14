#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
if [[ "${1:-}" == "--dump-env" ]]; then
  source "$2/setup.bash"
  exec /usr/bin/env -0
fi
exec /usr/bin/python3 "$@"
