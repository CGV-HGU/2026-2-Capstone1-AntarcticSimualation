#!/usr/bin/env bash
set -euo pipefail
isaac_root="${1:?Usage: bash $0 /absolute/path/to/isaac-sim}"
export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-/tmp/omniars_python_cache}"
exec "${isaac_root}/python.sh" "$(dirname "$0")/warthog_clean_asset_diagnostic.py"
