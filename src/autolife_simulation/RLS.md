# Robot Living Studio scenes

Both variants use the Autolife robot and the same ROS 2 joint and sensor
bridges. The Gazebo Fetch robot is not imported.

| Scene | Geometry and interaction |
| --- | --- |
| `rls` | Original textured scans and static triangle collisions from Gazebo's `environment.sdf`. |
| `rls2` | The same scanned room, with only the fridge and microwave replaced by openable simulation assets. |

## Build once

```bash
source scripts/activate_autolife_sim.sh
scripts/build_rls_scenes.sh --source-root ~/work/rls-digital-twin
```

The default source is the sibling `rls-digital-twin` repository. It is read
without modification. The builder downloads just two MolmoSpaces THOR archives
for the fridge and microwave. Its isolated `.cache/rls-build-env` keeps the
standalone authoring OpenUSD package separate from Isaac Sim's bundled OpenUSD.
Add `--variant rls` to build only the unmodified scan import.

Generated files are under `src/asset/usd/scenes/local/rls/` and `rls2/` and are
ignored by Git. Each scene includes its referenced assets and textures and can
run without the Gazebo source repository after building.

## Launch

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls2
```

Use `--scene-model rls` for the unmodified scans. The robot starts at
`(0, 0, 0.05)` in the original Gazebo frame; use `--robot-position X Y Z` to move
it. The scene provides `/World/OverviewCamera` and `/World/KitchenCamera`.

In `rls2`, Shift + left drag with the PhysX viewport interaction can pull the
fridge door, its interior drawers, and the microwave door. Appliance bases are
fixed. Passive damping lets doors move without a spring forcing them closed.
Both doors have protruding stainless pull handles with separate bar and
standoff colliders. The free space behind the bars is 6.5 cm for the fridge and
4 cm for the microwave. Handles belong to the moving door bodies, and the
fridge's original narrow asset handle is disabled to avoid duplicate geometry.
The original scanned cabinets, washing machine, furniture, and architecture
retain their static geometry.

## What is preserved

The saved Gazebo environment at source commit
`fe000332a974bc0dfaeb92f383f358a6beac0efb` contains seven meshes: `rls_2`,
`wall`, `table`, `sofa`, `open_kitchen`, `tea_table`, and `workstation`.
Manually spawned items that are absent from that SDF have no recorded placement
to import. The MeshLab COLLADA files declare Y-up, but their coordinates and
Gazebo collision point clouds are already Z-up; the importer preserves them.

`rls` preserves all seven source coordinate arrays and triangle counts.
`rls2` copies the six non-kitchen meshes and all textures byte for byte. It also
preserves every kitchen triangle, normal, and UV outside the two configured
appliance cutouts. The same cut removes old appliance triangles from both
rendering and collision, so frozen scanned doors cannot block the replacements.

The floor, walls, furniture, cabinet geometry, material graphs, lights, and
camera placements are inherited from `rls`. There are no replacement tables,
synthetic cabinet fronts, extra ceiling lights, or additional loose props.
Both variants share a light oak plank floor with diffuse, roughness, and normal
maps from [Poly Haven's Laminate Floor 02](https://polyhaven.com/a/laminate_floor_02).
The surface has its own UV mapping; the original ground collider's pose and
dimensions are retained. Map sources and hashes are recorded in
[the material credits](../asset/usd/materials/light_oak/README.md).
Appliance dimensions are fitted estimates, with small clearances for opening.
The replacement fridge is pulled forward 17 cm so its door clears the original
cabinet frame. A small backing panel behind its cutout and a countertop patch
under the microwave fill surfaces that the scan could not capture behind the
original appliances. These repairs stay within the appliance footprints.

Edit [config/rls2_layout.json](config/rls2_layout.json) to refine the two asset
placements or their scan cutouts, then rebuild. `source_manifest.json` records
source hashes and bounds; `layout_manifest.json` records the cutouts, retained
triangle counts, and replacement placements. Scanned assets and MolmoSpaces
assets retain their original licenses.

## Validation and previews

```bash
python3 -m unittest discover -s src/autolife_simulation/test -p test_scene_selection.py
.cache/rls-build-env/bin/python -m unittest discover -s src/autolife_simulation/test -p test_rls_assets.py
python src/autolife_simulation/scripts/validate_rls_scenes.py \
  --scene-model rls2 --capture-dir .cache/rls-hybrid-validation
```

Checks cover unchanged scan geometry/materials/lights, triangle removal only
inside appliance cutouts, valid joint frames, a falling object's ground contact,
actual fridge/microwave joint motion, handle collision raycasts, clear finger
gaps, and handle attachment during door movement. Optional PNGs are actual RTX renders
of the closed and opened appliances. Validation edits are never saved to assets.
