#!/usr/bin/env bash
# Import and open the official Unitree AS2 in an isolated flat-ground stage.
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"

if [[ -z "${isaac_root}" || ! -x "${isaac_root}/python.sh" ]]; then
    echo "Usage: $0 /absolute/path/to/isaac-sim" >&2
    exit 2
fi

export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-/tmp/omniars_python_cache}"
"${isaac_root}/python.sh" "${script_dir}/import_unitree_as2.py"
exec "${isaac_root}/python.sh" "${script_dir}/as2_flat_experiment.py"
