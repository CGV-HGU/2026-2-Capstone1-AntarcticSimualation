#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
if [[ "$#" -gt 0 ]]; then
    shift
fi

if [[ -z "${isaac_root}" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim" >&2
    echo "Alternatively, set ISAAC_SIM_ROOT." >&2
    exit 2
fi

if [[ ! -x "${isaac_root}/python.sh" ]]; then
    echo "Isaac Sim python.sh is missing or not executable: ${isaac_root}/python.sh" >&2
    exit 2
fi

# Warthog is the sole active ROS 2 sensor/control runtime.
exec "${script_dir}/run_rgb_camera.sh" "${isaac_root}" "$@"
