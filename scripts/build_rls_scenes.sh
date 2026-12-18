#!/usr/bin/env bash
set -euo pipefail
repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_root="${AUTOLIFE_RLS_SOURCE_ROOT:-$(dirname "$repository_root")/rls-digital-twin}"
variant=all
while [[ $# -gt 0 ]]; do
    case "$1" in
        --source-root) source_root="$2"; shift 2 ;;
        --variant) variant="$2"; shift 2 ;;
        -h|--help)
            echo "Usage: scripts/build_rls_scenes.sh [--source-root PATH] [--variant all|rls|rls2]"
            echo "Legacy scan importer. --variant rls imports the raw scan for comparison only."
            echo "The launcher uses the bundled rls_studio for --scene-model rls."
            echo "Run after sourcing scripts/activate_autolife_sim.sh."
            exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done
case "$variant" in all|rls|rls2) ;; *) echo "Unknown variant: $variant" >&2; exit 2 ;; esac
if [[ ! -f "$source_root/rls_fetch_ws/src/apps/low_level_planning/models/environment.sdf" ]]; then
    echo "RLS source was not found: $source_root. Set --source-root or AUTOLIFE_RLS_SOURCE_ROOT." >&2
    exit 1
fi
build_environment="$repository_root/.cache/rls-build-env"
if [[ ! -x "$build_environment/bin/python" ]]; then
    python3 -m venv "$build_environment"
fi
"$build_environment/bin/python" -m pip install --requirement "$repository_root/requirements/rls_scene_build.txt"
if [[ "$variant" != rls ]]; then
    python3 "$repository_root/src/autolife_simulation/scripts/download_rls_assets.py"
fi
"$build_environment/bin/python" "$repository_root/src/autolife_simulation/scripts/build_rls_scenes.py" \
    --source-root "$source_root" --variant "$variant"
