# Robot Living Studio

`--scene-model rls` opens the bundled studio in
[`rls_studio/scene.usda`](../asset/usd/scenes/local/rls_studio/scene.usda).
The launcher adds Autolife at `/World/autolife`. Keep the USD layers and
both the `furniture` and `textures` directories together. The room can run without Blender or Gazebo.
The default scene is still MolmoSpaces. `rls2` remains available separately.

## Launch from the repository root

For Linux, use the simulator environment described in the [README](../../README.md).

```bash
source scripts/activate_autolife_sim.sh
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls
```

For Windows, use PowerShell with the Isaac Sim 5.1 Python 3.11 environment
activated. For a local session without ROS 2, run

```powershell
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls --no-ros2-bridge --no-ros2-sensors
```

For a local ROS 2 test on Windows, the launcher can use Isaac's bundled Jazzy
libraries. The example restricts discovery to this computer. Keep hardware
controllers off this test domain.

```powershell
$env:ROS_DISTRO = "jazzy"
$env:ROS_LOCALHOST_ONLY = "1"
$env:ROS_DOMAIN_ID = "86"
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls --headless --steps 120
```

The simulator uses 120 Hz physics and 30 Hz rendering. Headless camera and
LiDAR publishers need rendered frames. For physics alone, pass both
`--no-ros2-bridge` and `--no-ros2-sensors`. Windows uses Direct3D 12 with
extension file watching disabled to avoid reloading Kit extensions at startup.

## Coordinates and interaction

The room inherits the registration in `RLS_cabinet_fixed.blend` against
`robi_system_autolife/assets/envs/rls_env/pcd`. Units are metres with Z up.
The floor collider ends at Z = 0. The default fixed base starts at
`(0, 0, 0.001)` with identity orientation, leaving the wheel mesh within 1 mm
of the ground. Override the pose using `--robot-position X Y Z`. Cameras live
at `/World/OverviewCamera`, `/World/KitchenCamera` and `/World/LoungeCamera`.

During playback, hold Shift before pressing the left mouse button on a handle.
Look from the washer side toward the kitchen and drag the right cupboard
handle to the right. The RLS launcher clears **Mouse Grab Ignore Invisible**
under **Window → Physics → Settings → Mouse Interaction** so PhysX can grab
the invisible shapes behind the visible handles. If you open the USD directly,
clear the same checkbox manually.

The left toolbar shows a pause icon while physics is running. If it shows a
play triangle, press Play before dragging. Pause and Stop both cancel a base
drag. After Stop → Play, the launcher reconnects the robot to the new physics
view before reading its joints. Leave snapping off for physical interaction.

The RLS launcher places the runtime robot and its sensor overlays in the
USD session layer so the room asset can be reused on the next launch. Keep
the room file separate from any full-scene exports.

## Kitchen mechanisms

Each kitchen joint is at
`/World/Geometry/<name>/Joint` and its rigid body at the sibling `Body`.
All start closed at zero. Signs refer to each joint's local axis.

| Name | Axis | Open limit | Motion |
| --- | --- | ---: | --- |
| CabinetLeft | Z | −96° | Left outside hinge |
| CabinetRight | Z | +96° | Right outside hinge |
| Fridge | Z | +88° | Lower door and bins swing out |
| Microwave | Z | −98° | Side swing |
| Dishwasher | X | +77° | Bottom hinge drops forward |
| Washer | Y | −100° | Side swing of the round door |
| DetergentDrawer | Z | +0.16 m | Tray slides toward the user |

Passive joints allow contact with the robot. The validator temporarily
drives them to test travel. No motion is baked into the USD. The top freezer,
other cabinets and large fixtures remain fixed. Render meshes use USD
Preview Surface approximations of the Blender materials. Contacts use simplified
static meshes, boxes and a cylinder. Moving parts ignore their own fixed
kitchen shell. Masses and damping are estimates for simulation.

## Moving the furniture

Press **Play**. Hold **Shift** and drag with the **left mouse button**.
Grab near the centre of a seat or tabletop to move the whole piece. Pull
gently, since a high grab can tip a light chair. On a mesh swivel chair,
pull an armrest sideways to turn the seat, or grab the centre column near
the floor to move the base. Move the chair away from the conference table
first if the armrests catch its edge.

Each item under `/World/Furniture` references an individual file in
[`rls_studio/furniture`](../asset/usd/scenes/local/rls_studio/furniture).
For reuse, keep that folder with its textures and reference the desired
`.usdc` file. Its default prim is `/Model`, with its origin at floor height.
Position its parent before Play. The coffee table is a static collider. The other 19 items are free to move.

| Item | USD names | Behaviour |
| --- | --- | --- |
| 14 regular chairs | ArchChair01–03, ShellChair01–05, DeskChair, OfficeChair01–02, HighChair, SledChair, SideChair | One free rigid body each |
| Two mesh office chairs | SwivelChair01, SwivelChair02 | Free base with a separate rotating seat and backrest |
| Stool | Stool | One free rigid body |
| Two small tables | SideTable, FoldingTable | Move as units with their tops and legs |
| Coffee table | CoffeeTable | Fixed in the lounge, with collision on the tabletop, pedestal and foot |

The two `Swivel` joints connect `Base` and `Seat` about local Z. They allow
continuous rotation with damping and no return spring. Five low-friction
contacts approximate the casters. Individual wheels do not spin. The folding
table moves as one piece. Its legs stay extended. Mass and friction are
estimates. The large conference table, sofa, desks and equipment stay fixed.

The sled chair starts 12.5 cm clear of its original location to avoid the
projection screen. The high chair starts 2.5 cm farther from the wall.
All other items retain their surveyed XY positions and all retain their yaw.

## Validate or rebuild

Use a separate Python environment with OpenUSD and NumPy for the first
command. Use Isaac Sim Python for the second.

```bash
python -m unittest discover -s src/autolife_simulation/test -p test_rls_studio.py
python src/autolife_simulation/scripts/validate_rls_scenes.py --scene-model rls --capture-dir .cache/rls-check
```

The checks cover portable asset references, floor contact, cabinet hinge
direction, four handle raycasts, signed movement and return to closed.
The fixed coffee table must support a 1 kg sphere without moving.
All 19 movable items must settle, respond to a vertical velocity and land again. Both seats must rotate relative to their bases while the
joint pivots stay within 2 mm of each other.
Omit `--capture-dir` to skip RTX images. The validator uses a temporary
session layer. The test ball is invisible.

To regenerate the room after editing the supplied Blender file, use Blender
5.1 with its bundled OpenUSD bindings. The exporter reads frame 1 and uses
the named pivot objects and the sibling `rls_furniture.py` module. Pass `-- /path/to/output` after the script to export
a separate copy. The default command rewrites the bundled studio directory.

```bash
blender -b --factory-startup --disable-autoexec /path/to/RLS_cabinet_fixed.blend --python-exit-code 1 -P src/autolife_simulation/scripts/export_rls_studio.py
```

## Legacy scan workflow

```bash
source scripts/activate_autolife_sim.sh
scripts/build_rls_scenes.sh --source-root ~/work/rls-digital-twin --variant rls2
python src/autolife_simulation/scripts/start_autolife_simulation.py --scene-model rls2
```

The importer produces the raw comparison scan in `scenes/local/rls` and the
hybrid scan in `scenes/local/rls2`. Both directories are ignored by Git.
The builder's `--variant rls` option imports only the raw scan. Neither
operation changes the bundled `rls_studio`. The hybrid build downloads the
two THOR appliance archives and uses a separate authoring environment.

In `rls2`, Shift + left drag with the PhysX viewport interaction can pull the
fridge door, its interior drawers, and the microwave door. Appliance bases are
fixed. Passive damping lets doors move without a spring forcing them closed.
Both doors have protruding stainless pull handles with separate bar and
standoff colliders. The free space behind the bars is 6.5 cm for the fridge and
4 cm for the microwave. Handles belong to the moving door bodies, and the
fridge's original narrow asset handle is disabled to avoid duplicate geometry.
The original scanned cabinets, washing machine, furniture, and architecture
retain their static geometry.

### Scan provenance

The saved Gazebo environment at source commit
`fe000332a974bc0dfaeb92f383f358a6beac0efb` contains seven meshes: `rls_2`,
`wall`, `table`, `sofa`, `open_kitchen`, `tea_table`, and `workstation`.
Manually spawned items that are absent from that SDF have no recorded placement
to import. The MeshLab COLLADA files declare Y-up, but their coordinates and
Gazebo collision point clouds are already Z-up; the importer preserves them.

The raw scan import preserves all seven source coordinate arrays and triangle counts.
`rls2` copies the six non-kitchen meshes and all textures byte for byte. It also
preserves every kitchen triangle, normal, and UV outside the two configured
appliance cutouts. The same cut removes old appliance triangles from both
rendering and collision, so frozen scanned doors cannot block the replacements.

The floor, walls, furniture, cabinet geometry, material graphs, lights, and
camera placements are inherited from the raw scan import. There are no replacement tables,
synthetic cabinet fronts, extra ceiling lights, or additional loose props.
The two scan exports share a light oak plank floor with diffuse, roughness, and normal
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

### Legacy checks

```bash
.cache/rls-build-env/bin/python -m unittest discover -s src/autolife_simulation/test -p test_rls_assets.py
python src/autolife_simulation/scripts/validate_rls_scenes.py --scene-model rls2 --capture-dir .cache/rls-hybrid-validation
```
