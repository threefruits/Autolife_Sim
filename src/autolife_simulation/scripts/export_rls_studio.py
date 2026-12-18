"""Export RLS_cabinet_fixed.blend from Blender 5.1 into a portable Isaac stage.

blender -b --factory-startup --disable-autoexec RLS_cabinet_fixed.blend \
    --python-exit-code 1 -P src/autolife_simulation/scripts/export_rls_studio.py
Run outside Isaac. The saved room is already aligned in metres to the planner.
"""
from collections import defaultdict
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rls_furniture import FURNITURE, export_furniture

OUT = Path(__file__).resolve().parents[2] / "asset/usd/scenes/local/rls_studio"
if "--" in sys.argv:
    OUT = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
(OUT / "textures").mkdir(exist_ok=True, parents=True)
scene = bpy.context.scene
scene.frame_set(1)
# Limit cosmetic tessellation for real-time rendering.
for ob in scene.objects:
    if ob.type == "CURVE":
        ob.data.bevel_resolution = min(1, ob.data.bevel_resolution)
    for mod in ob.modifiers:
        if mod.type == "BEVEL":
            mod.segments = min(2, mod.segments)
        if mod.type == "SUBSURF":
            mod.levels = min(1, mod.levels)
bpy.context.view_layer.update()
objects = bpy.data.objects
deps = bpy.context.evaluated_depsgraph_get()
# Blender pivot, local axis, signed limit (degrees or metres), mass, collider sources.
PARTS = {
    "Fridge": ("Fresh food", "Z", 88, 6.0, [
        ("Panel", "Door • satin silver"), ("Handle", "Satin front"),
        ("TopBin", "Crystal door pocket.002"), ("BottomBin", "Crystal door pocket"),
        ("MiddleBin", "Crystal door pocket.001")]),
    "Microwave": ("Oven • glass door", "Z", -98, 1.4, [
        ("Panel", "Hinged panel"), ("Handle", "Arched pull")]),
    "Dishwasher": ("Drop-down door", "X", 77, 4.2, [
        ("Panel", "Door core"), ("Fascia", "Fascia • open pocket"),
        ("Handle", "Upper grip")]),
    "CabinetLeft": ("Upper door 03", "Z", -96, 2.3, [
        ("Panel", "Quarter cut ash.002"), ("Handle", "Centre • groove"),
        ("SupportA", "Spacer"), ("SupportB", "Spacer.001")]),
    "CabinetRight": ("Upper door 04", "Z", 96, 2.3, [
        ("Panel", "Quarter cut ash.003"), ("Handle", "Centre • groove.001"),
        ("SupportA", "Spacer.002"), ("SupportB", "Spacer.003")]),
    "Washer": ("Porthole assembly", "Y", -100, 1.75, [
        ("Porthole", "Door • silver trim")]),
    "DetergentDrawer": ("Detergent drawer", "Z", 0.16, 0.42, [
        ("Front", "Pull • cutout"), ("Tray", "Tray")]),
}
joints = {k: objects[info[0] + " · joint"] for k, info in PARTS.items()}
moving = {child: name for name, joint in joints.items() for child in joint.children_recursive}
stage = Usd.Stage.CreateNew(str(OUT / "scene.usda"))
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1)
stage.SetTimeCodesPerSecond(120)
phys = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
phys.CreateGravityDirectionAttr((0, 0, -1))
phys.CreateGravityMagnitudeAttr(9.81)
geom = "/World/Geometry"
UsdGeom.Xform.Define(stage, geom)
UsdGeom.Scope.Define(stage, "/World/Looks")
materials = {}


def material(m, stage=stage, materials=materials, scope="/World/Looks"):
    if m in materials:
        return materials[m]
    path = scope + "/M%03d" % len(materials)
    mat = UsdShade.Material.Define(stage, path)
    mat.GetPrim().SetDisplayName(m.name if m else "Default")
    shader = UsdShade.Shader.Define(stage, path + "/Preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    T = Sdf.ValueTypeNames
    nodes = list(m.node_tree.nodes) if m and m.node_tree else []
    bs = next((n for n in nodes if n.type == "BSDF_PRINCIPLED"), None)
    tex = next((n.image for n in nodes if n.type == "TEX_IMAGE" and n.image), None)
    color = bs.inputs["Base Color"].default_value[:3] if bs else (.55, .55, .55)
    base = shader.CreateInput("diffuseColor", T.Color3f)
    base.Set(Gf.Vec3f(*color))
    if bs:
        for source, target in [("Roughness", "roughness"), ("Metallic", "metallic")]:
            shader.CreateInput(target, T.Float).Set(float(bs.inputs[source].default_value))
        strength = min(3, bs.inputs["Emission Strength"].default_value)
        ec = bs.inputs["Emission Color"].default_value[:3]
        if strength and max(ec):
            shader.CreateInput("emissiveColor", T.Color3f).Set(Gf.Vec3f(*ec) * strength)
        if any(n.type == "BSDF_TRANSPARENT" for n in nodes) or bs.inputs["Transmission Weight"].default_value > .3:
            # Use dielectric PET/glass in RTX. Blender mixes the reflective
            # Principled lobe separately from its transparency node.
            shader.GetInput("metallic").Set(0.0)
            shader.CreateInput("opacity", T.Float).Set(.24)
    if tex:
        dst = Path(stage.GetRootLayer().realPath).parent / "textures" / Path(tex.name).name
        dst.parent.mkdir(exist_ok=True)
        dst.write_bytes(tex.packed_file.data if tex.packed_file else Path(bpy.path.abspath(tex.filepath)).read_bytes())
        uv = UsdShade.Shader.Define(stage, path + "/UV")
        uv.CreateIdAttr("UsdPrimvarReader_float2")
        uv.CreateInput("varname", T.Token).Set("st")
        img = UsdShade.Shader.Define(stage, path + "/Texture")
        img.CreateIdAttr("UsdUVTexture")
        img.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./textures/" + dst.name))
        img.CreateInput("sourceColorSpace", T.Token).Set("sRGB")
        for axis in "ST":
            img.CreateInput("wrap" + axis, T.Token).Set("repeat")
        img.CreateInput("st", T.Float2).ConnectToSource(uv.CreateOutput("result", T.Float2))
        base.ConnectToSource(img.CreateOutput("rgb", T.Float3))
        if tex.name.startswith(("leaf_", "dry_erase", "mesh_weave")) or "ink.png" in tex.name:
            shader.CreateInput("opacity", T.Float).ConnectToSource(img.CreateOutput("a", T.Float))
            shader.CreateInput("opacityThreshold", T.Float).Set(.35)
    mat.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput("surface", T.Token))
    materials[m] = mat
    return mat


def array(items, key, width, dtype=np.float32):
    out = np.empty(len(items) * width, dtype=dtype)
    items.foreach_get(key, out)
    return out.reshape(-1, width)


def points(me, mx):
    p = array(me.vertices, "co", 3)
    return p @ mx[:3, :3].T + mx[:3, 3]


def level_floor_boards(xyz, faces):
    """Seat the tilted visual planks on the planner's flat z=0 contact plane."""
    labels = np.arange(len(xyz))
    while True:
        previous = labels.copy()
        np.minimum.at(labels, faces, labels[faces].min(axis=1)[:, None])
        labels = labels[labels]
        if np.array_equal(previous, labels):
            break
    a, b, c = xyz[faces].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    # Use the widest planar triangle of each board, leaving bevels and UVs intact.
    order = np.argsort(-np.abs(normals[:, 2]))
    _, first = np.unique(labels[faces[order, 0]], return_index=True)
    ids, board = np.unique(labels, return_inverse=True)
    normal = normals[order[first]]
    slope = normal[:, :2] / normal[:, 2:3]
    xyz[:, 2] += np.sum(xyz[:, :2] * slope[board], axis=1)
    top = np.full(len(ids), -np.inf)
    np.maximum.at(top, board, xyz[:, 2])
    xyz[:, 2] -= top[board]


def mesh_prim(layer, path, segments, visible, level_floor=False):
    # Batch by finish instead of creating thousands of render prims.
    offsets = np.cumsum([0] + [len(item[0]) for item in segments[:-1]])
    xyz = np.concatenate([item[0] for item in segments])
    indices = np.concatenate([item[1] + i for i, item in zip(offsets, segments)]).astype(np.int32)
    if level_floor:
        level_floor_boards(xyz, indices)
    m = UsdGeom.Mesh.Define(layer, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(xyz, dtype=np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(indices), 3, np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.ravel()))
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateExtentAttr([Gf.Vec3f(*map(float, bound)) for bound in (xyz.min(0), xyz.max(0))])
    if visible:
        normals = np.concatenate([item[2] for item in segments])
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(np.round(normals, 4), np.float32)))
        m.SetNormalsInterpolation("faceVarying")
        m.CreateDoubleSidedAttr(True)
        if any(item[3] is not None for item in segments):
            st = np.concatenate([item[3] if item[3] is not None else np.zeros((item[1].size, 2)) for item in segments])
            UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, "faceVarying").Set(
                Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(st, np.float32)))
    return m


def collider(shape):
    shape.CreatePurposeAttr("guide")
    shape.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(shape.GetPrim()).CreateCollisionEnabledAttr(True)


def box(path, center, size):
    shape = UsdGeom.Cube.Define(stage, path)
    shape.CreateSizeAttr(1)
    shape.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    shape.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    collider(shape)


box("/World/Ground", (.65, .15, -.05), (12.6, 8.1, .1))
furniture = {child: name for name, source, _, _ in FURNITURE
             for child in objects[source].children_recursive}
furniture_batches = defaultdict(list)
batches = defaultdict(list)
for o in scene.objects:
    if o.hide_render or o.type not in {"MESH", "FONT", "CURVE"} or o.name.endswith("| RLS"):
        continue
    if o in furniture:
        furniture_batches[furniture[o]].append(o)
        continue
    if o in moving:
        key = moving[o]
    else:
        coll = o.users_collection[0].name[:2]
        if coll in {"10", "11", "51", "52"} or o.parent and o.parent.name == "Dishwasher":
            key = "Kitchen"
        elif coll in {"05", "06", "07", "08", "09", "46", "47"}:
            key = "Ceiling"
        elif coll in {"01", "02", "03", "04"}:
            key = "Architecture"
        elif coll in {"40", "41", "42", "43", "44", "45"}:
            key = "Annex"
        else:
            key = "Furnishings"
    batches[key].append(o)


def collect_meshes(items, inverse, key=None):
    dynamic = key is None or key in PARTS
    buffers = defaultdict(list)
    solids = []
    for o in items:
        ev = o.evaluated_get(deps)
        me = ev.to_mesh()
        if not me or not len(me.polygons):
            ev.to_mesh_clear()
            continue
        mat = np.array(inverse @ ev.matrix_world, dtype=np.float32)
        xyz = points(me, mat)
        normal = array(me.corner_normals, "vector", 3) @ np.linalg.inv(mat[:3, :3])
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-9)
        uv = array(me.uv_layers.active.data, "uv", 2) if me.uv_layers.active else None
        tri = array(me.loop_triangles, "vertices", 3, np.int32)
        loops = array(me.loop_triangles, "loops", 3, np.int32)
        if np.linalg.det(mat[:3, :3]) < 0:
            tri, loops = tri[:, ::-1], loops[:, ::-1]
        slots = array(me.loop_triangles, "material_index", 1, np.int32).ravel()
        for i in np.unique(slots):
            sel = slots == i
            corners = loops[sel].ravel()
            finish = ev.material_slots[int(i)].material if i < len(ev.material_slots) else None
            has_uv = finish and finish.node_tree and any(node.type == "TEX_IMAGE" for node in finish.node_tree.nodes)
            buffers[finish].append((xyz, tri[sel], normal[corners], uv[corners] if uv is not None and has_uv else None))
        if (not dynamic and key != "Ceiling" and o.type == "MESH"
                and not o.users_collection[0].name.startswith("01 ")
                and max(o.dimensions) > .055 and sorted(o.dimensions)[1] > .009):
            # Pre-bevel geometry keeps static mesh cooking cheap. Preserve openings.
            base = o.data
            t = array(base.loop_triangles, "vertices", 3, np.int32)
            if len(t):
                p = points(base, mat)
                if np.linalg.det(mat[:3, :3]) < 0:
                    t = t[:, ::-1]
                a, b, c = p[t].transpose(1, 0, 2)
                valid = np.linalg.norm(np.cross(b-a, c-a), axis=1) > 1e-7
                if valid.any():
                    solids.append((p, t[valid]))
        ev.to_mesh_clear()
    return buffers, solids


def draw_furniture(asset, parent, items, inverse, cache):
    buffers, _ = collect_meshes(items, inverse)
    for i, (finish, segments) in enumerate(buffers.items()):
        shape = mesh_prim(asset, parent + "/Surface_%03d" % i, segments, True)
        mat = material(finish, asset, cache, "/Model/Looks")
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(mat)


def export_batch(key, items):
    dynamic = key in PARTS
    inverse = joints[key].matrix_world.inverted() if dynamic else Matrix.Identity(4)
    buffers, solids = collect_meshes(items, inverse, key)
    filename = ("Fixed" if key in ("Annex", "Furnishings") else "") + key + ".usdc"
    layer = Usd.Stage.CreateNew(str(OUT / filename))
    UsdGeom.SetStageUpAxis(layer, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(layer, 1)
    layer.SetDefaultPrim(UsdGeom.Xform.Define(layer, "/Model").GetPrim())
    dest = geom + "/" + key
    root = UsdGeom.Xform.Define(stage, dest)
    if dynamic:
        root = UsdGeom.Xform.Define(stage, dest + "/Body")
    bindings = []
    for i, (m, segments) in enumerate(buffers.items()):
        name = "Surface_%03d" % i
        floor = key == "Architecture" and m and m.name == "Floor"
        mesh_prim(layer, "/Model/" + name, segments, True, level_floor=floor)
        bindings.append((name, material(m)))
    if solids:
        proxy = mesh_prim(layer, "/Model/Collision", solids, False)
        collider(proxy)
        UsdPhysics.MeshCollisionAPI.Apply(proxy.GetPrim()).CreateApproximationAttr("none")
    layer.GetRootLayer().Save()
    root.GetPrim().GetReferences().AddReference("./" + filename)
    for name, m in bindings:
        prim = stage.GetPrimAtPath(root.GetPath().AppendChild(name))
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(m)
    print(key, len(items), "objects", sum(len(b[1]) for v in buffers.values() for b in v), "triangles", flush=True)


for key, batch in sorted(batches.items()):
    export_batch(key, batch)


export_furniture(stage, OUT / "furniture", objects, furniture_batches, draw_furniture)


def add_body(name, spec):
    _, axis, limit, mass, parts = spec
    pivot = joints[name].matrix_world.copy()
    pos = Gf.Vec3d(*pivot.translation)
    q = pivot.to_quaternion().normalized()
    orientation = Gf.Quatf(q.w, Gf.Vec3f(q.x, q.y, q.z))
    path = geom + "/" + name
    body = UsdGeom.Xform.Get(stage, path + "/Body")
    body.AddTranslateOp().Set(pos)
    body.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(orientation)
    prim = body.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
    # Filter the fixed casing only. The robot still contacts shelves and all doors.
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().AddTarget(geom + "/Kitchen/Collision")
    for label, source in parts:
        o = objects[source]
        if moving.get(o) != name:
            raise ValueError(f"{source} is not part of {name}")
        local = pivot.inverted() @ o.matrix_world
        xyz = np.array([local @ Vector(c) for c in o.bound_box])
        center = (xyz.max(0) + xyz.min(0)) / 2
        size = np.maximum(np.ptp(xyz, axis=0), .004)
        collider_path = path + "/Body/" + label
        if name == "Washer":
            shape = UsdGeom.Cylinder.Define(stage, collider_path)
            shape.CreateAxisAttr("Z")
            shape.CreateRadiusAttr(.238)
            shape.CreateHeightAttr(.061)
            shape.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
            collider(shape)
        else:
            box(collider_path, center, size)
    angular = name != "DetergentDrawer"
    schema = UsdPhysics.RevoluteJoint if angular else UsdPhysics.PrismaticJoint
    joint = schema.Define(stage, path + "/Joint")
    joint.CreateBody1Rel().SetTargets([body.GetPath()])
    joint.CreateAxisAttr(axis)
    joint.CreateLocalPos0Attr(Gf.Vec3f(*pos))
    joint.CreateLocalRot0Attr(orientation)
    joint.CreateLocalPos1Attr(Gf.Vec3f(0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1))
    joint.CreateLowerLimitAttr(min(0, limit))
    joint.CreateUpperLimitAttr(max(0, limit))
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular" if angular else "linear")
    drive.CreateStiffnessAttr(0)
    drive.CreateDampingAttr(.1 if angular else 5)
    drive.CreateTargetVelocityAttr(0)
    drive.CreateMaxForceAttr(15)


for name, spec in PARTS.items():
    add_body(name, spec)
UsdGeom.Scope.Define(stage, "/World/Lighting")
sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Fill")
sky.CreateIntensityAttr(160)
for i, (x, y) in enumerate((x, y) for x in (-4.35, -2.6, -.85, .9, 2.65, 4.4, 5.95)
                           for y in (-2.15, .32, 2.65)):
    panel = UsdLux.RectLight.Define(stage, f"/World/Lighting/Panel{i:02}")
    panel.AddTranslateOp().Set(Gf.Vec3d(x, y, 2.48))
    panel.CreateWidthAttr(.80)
    panel.CreateHeightAttr(.80)
    panel.CreateIntensityAttr(11200)
    panel.CreateColorAttr((1, .956, .894))
# Support the counter and the ceiling with broad indirect light sources.
for name, loc, angle, width, height, intensity in [
    ("Counter", (-2.8, -3.19, 1.48), 0, 3, .045, 17000),
    ("Front", (-2.9, -1.5, 1.5), -90, 3.7, .70, 2500),
    ("Bounce", (-2.1, .4, 1.9), 180, 4, 4, 600),
    ("LoungeBounce", (3.7, .8, 1.9), 180, 3, 3, 600),
]:
    panel = UsdLux.RectLight.Define(stage, "/World/Lighting/" + name)
    panel.AddTranslateOp().Set(Gf.Vec3d(*loc))
    panel.AddRotateXOp().Set(angle)
    panel.CreateWidthAttr(width)
    panel.CreateHeightAttr(height)
    panel.CreateIntensityAttr(intensity)
    panel.CreateColorAttr((1, .956, .894))
for key in ("Cool LED • ceiling", "Tungsten cavity light"):
    src = objects[key]
    led = UsdLux.SphereLight.Define(stage, "/World/Lighting/" + ("Fridge" if "Cool" in key else "Oven"))
    led.AddTranslateOp().Set(Gf.Vec3d(*src.matrix_world.translation))
    led.CreateColorAttr(Gf.Vec3f(*src.data.color))
    led.CreateRadiusAttr(.018)
    led.CreateIntensityAttr(98000 if "Cool" in key else 22000)
for name, eye, target, lens in [
    ("OverviewCamera", (1.23, 2.45, 1.95), (-1.47, -.73, .84), 16),
    ("KitchenCamera", (-3, -1.2, 1.35), (-2.98, -3.21, 1.05), 12),
    ("LoungeCamera", (1.05, 2.63, 1.55), (4.4, 1.04, .89), 17),
]:
    cam = UsdGeom.Camera.Define(stage, "/World/" + name)
    cam.CreateFocalLengthAttr(lens)
    cam.CreateHorizontalApertureAttr(36)
    cam.CreateVerticalApertureAttr(20.25)
    cam.CreateClippingRangeAttr((.01, 100))
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())
stage.GetRootLayer().Save()
print("Saved", OUT, "with", len(PARTS), "passive joints", flush=True)
