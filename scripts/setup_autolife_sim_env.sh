#!/usr/bin/env bash
set -euo pipefail

environment_name="${AUTOLIFE_SIM_ENV_NAME:-autolife_sim}"
repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
requirements_file="$repository_root/requirements/autolife_sim.txt"
accept_licenses=false

for argument in "$@"; do
    case "$argument" in
        --accept-licenses)
            accept_licenses=true
            ;;
        -h|--help)
            echo "Usage: scripts/setup_autolife_sim_env.sh [--accept-licenses]"
            echo ""
            echo "Install Python 3.11, Isaac Sim 5.1, and MolmoSpaces resources."
            echo "--accept-licenses  Accept the NVIDIA Omniverse EULA non-interactively."
            exit 0
            ;;
        *)
            echo "Unknown argument: $argument" >&2
            exit 2
            ;;
    esac
done

initialize_conda() {
    if [[ "$(type -t conda 2>/dev/null || true)" == "function" ]]; then
        return
    fi
    if command -v conda >/dev/null 2>&1; then
        eval "$(conda shell.bash hook)"
        return
    fi
    if [[ -n "${CONDA_EXE:-}" && -x "$CONDA_EXE" ]]; then
        eval "$("$CONDA_EXE" shell.bash hook)"
        return
    fi
    echo "Conda was not found. Install Miniconda or Miniforge and retry." >&2
    exit 1
}

environment_exists() {
    conda env list | awk 'NF >= 2 && $1 !~ /^#/ {print $1}' | grep -Fqx "$1"
}

initialize_conda

if ! environment_exists "$environment_name"; then
    source_environment="${AUTOLIFE_SIM_CLONE_FROM:-}"
    if [[ -n "$source_environment" ]] && ! environment_exists "$source_environment"; then
        echo "Clone source environment does not exist: $source_environment" >&2
        exit 1
    fi

    if [[ -n "$source_environment" ]]; then
        echo "Creating $environment_name from the existing $source_environment environment ..."
        conda create --name "$environment_name" --clone "$source_environment" --yes
    else
        echo "Creating $environment_name with Python 3.11 ..."
        conda create --name "$environment_name" python=3.11 pip --yes
    fi
fi

conda run --no-capture-output --name "$environment_name" python -c '
import sys
if sys.version_info[:2] != (3, 11):
    raise SystemExit("autolife_sim requires Python 3.11; select or create a Python 3.11 environment.")
'

if [[ "$accept_licenses" == true ]]; then
    export OMNI_KIT_ACCEPT_EULA=YES
fi

conda run --name "$environment_name" python -m pip install --upgrade pip
# Resolve both together to preserve Isaac Sim's dependency constraints.
conda run --no-capture-output --name "$environment_name" \
    python -m pip install 'isaacsim[all,extscache]==5.1.0.0' \
    --extra-index-url https://pypi.nvidia.com --requirement "$requirements_file"

conda run --no-capture-output --name "$environment_name" python -c '
import importlib.metadata as metadata

expected = {
    "isaacsim": "5.1.0.0",
    "numpy": "1.26.0",
    "pyarrow": "21.0.0",
    "molmospaces_resources": "0.0.1b4",
    "click": "8.1.7",
}
actual = {name: metadata.version(name) for name in expected}
if actual != expected:
    raise SystemExit(f"Version mismatch: expected={expected}, actual={actual}")
from molmospaces_resources import HFRemoteStorage, ResourceManager
# HFRemoteStorage imports Datasets lazily during its first archive download.
# Import and exercise its Arrow/NumPy dependencies now to catch ABI conflicts.
import datasets
import numpy as np
import pyarrow as pa
assert pa.array(np.array([1, 2, 3])).to_pylist() == [1, 2, 3]
assert datasets.Dataset.from_dict({"value": [1, 2, 3]})["value"] == [1, 2, 3]
print("autolife_sim environment is ready:", actual)
'

echo "Repository: $repository_root"
echo "Activate:   source scripts/activate_autolife_sim.sh"
