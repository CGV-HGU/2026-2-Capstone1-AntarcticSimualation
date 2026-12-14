#!/usr/bin/env bash
# Minimal asset-only drivetrain check; intentionally bypasses tile streaming.
set -euo pipefail

isaac_root="${1:-${ISAAC_SIM_ROOT:-}}"
if [[ -z "${isaac_root}" || ! -x "${isaac_root}/python.sh" ]]; then
    echo "Usage: bash $0 /absolute/path/to/isaac-sim" >&2
    exit 2
fi
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-/tmp/omniars_python_cache}"
exec "${isaac_root}/python.sh" "${script_dir}/warthog_flat_pivot_diagnostic.py"
