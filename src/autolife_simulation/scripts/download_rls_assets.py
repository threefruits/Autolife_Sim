#!/usr/bin/env python3
"""Install only the two appliance archives used by the scanned RLS variant."""

import json
import os
from pathlib import Path

from molmospaces_resources import HFRemoteStorage, ResourceManager
from molmospaces_resources.behaviors import InstallMode

ROOT = Path(__file__).resolve().parents[3]


def main():
    layout = json.loads((Path(__file__).parents[1] / "config/rls2_layout.json").read_text())
    manager = ResourceManager(
        remote_storage=HFRemoteStorage(
            repo_id="allenai/molmospaces", repo_prefix="isaac", token=os.environ.get("HF_TOKEN")
        ),
        data_type_to_source_to_version={"objects": {"thor": "20260128"}},
        symlink_dir=ROOT / "src/asset/usd/molmospaces",
        cache_dir=Path(os.environ.get("AUTOLIFE_MOLMOSPACE_CACHE", ROOT / ".cache/molmospaces")),
        source_overrides={("objects", "thor"): {"install_mode": InstallMode.ON_DEMAND}},
        force_install=True,
    )
    manager.setup()
    manager.install_packages("objects", {"thor": layout["asset_archives"]})
    print("RLS fridge and microwave assets are ready.")


if __name__ == "__main__":
    main()
