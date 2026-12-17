#!/usr/bin/env python3
"""Build the original RLS scans and a variant with two openable appliances.

Run through scripts/build_rls_scenes.sh, which isolates authoring OpenUSD from
Isaac Sim's bundled OpenUSD. All generated references are relative paths.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdUtils, Vt

ROOT = Path(__file__).resolve().parents[3]
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
LAYOUT_PATH = Path(__file__).parents[1] / "config/rls2_layout.json"
OUTPUT_ROOT = ROOT / "src/asset/usd/scenes/local"
WOOD_MATERIAL_ROOT = ROOT / "src/asset/usd/materials/light_oak"


def relative(path, anchor):
    return os.path.relpath(path, start=anchor).replace(os.sep, "/")


def read_scan(path):
    """Read the MeshLab triangle export without applying its erroneous Y_UP tag.

    Gazebo uses these meshes directly in a Z-up world. Their vertex Z ranges
    and the source collision point clouds confirm that the data is already Z up.
    Reject different COLLADA structures rather than silently losing transforms.
    """
    doc = ET.parse(path)
    nodes = doc.findall(".//c:visual_scene/c:node", NS)
    for node in nodes:
        if any(
            node.find(f"c:{tag}", NS) is not None
            for tag in ("matrix", "rotate", "translate", "scale", "node")
        ):
            raise ValueError(f"Unexpected COLLADA node transform in {path}")
    meshes = doc.findall(".//c:geometry/c:mesh", NS)
    if len(meshes) != 1:
        raise ValueError(f"Expected one scanned mesh in {path}")
    mesh = meshes[0]
    sources = {}
    for source in mesh.findall("c:source", NS):
        stride = int(source.find("c:technique_common/c:accessor", NS).get("stride"))
        sources[source.get("id")] = np.fromstring(
            source.find("c:float_array", NS).text, sep=" ", dtype=np.float32
        ).reshape(-1, stride)
    vertices = mesh.find("c:vertices/c:input", NS)
    points = sources[vertices.get("source")[1:]]
    triangles = mesh.find("c:triangles", NS)
    inputs = triangles.findall("c:input", NS)
    width = max(int(item.get("offset")) for item in inputs) + 1
    indices = np.fromstring(triangles.find("c:p", NS).text, sep=" ", dtype=np.int32).reshape(
        -1, width
    )
    result = {"points": points}
    for item in inputs:
        index = indices[:, int(item.get("offset"))]
        semantic = item.get("semantic")
        if semantic == "VERTEX":
            result["faces"] = index.reshape(-1, 3)
        elif semantic in ("NORMAL", "TEXCOORD"):
            result[semantic.lower()] = sources[item.get("source")[1:]][index]
    if not np.isfinite(points).all() or result["faces"].max() >= len(points):
        raise ValueError(f"Invalid mesh coordinates or topology in {path}")
    result["texture"] = path.parent / doc.find(".//c:library_images/c:image/c:init_from", NS).text
    return result


def material(stage, name, color=(0.7, 0.7, 0.7), roughness=0.5, metallic=0.0, texture=None):
    mat = UsdShade.Material.Define(stage, f"/World/Looks/{name}")
    shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    if texture:
        reader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("UV"))
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Texture"))
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(texture))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            reader.ConnectableAPI(), "result"
        )
        shader.GetInput("diffuseColor").ConnectToSource(tex.ConnectableAPI(), "rgb")
    return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def box(stage, path, position, size, mat, collision=True):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*position))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    bind(cube.GetPrim(), mat)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def wood_ground(stage, output):
    """Use a light oak surface while retaining the original box collision."""
    texture_paths = {}
    for suffix in ("diff", "rough", "nor_gl"):
        name = f"laminate_floor_02_{suffix}_1k.jpg"
        destination = output / "textures" / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(WOOD_MATERIAL_ROOT / name, destination)
        texture_paths[suffix] = relative(destination, output)
    mat = material(stage, "Floor", roughness=0.65, texture=texture_paths["diff"])
    shader = UsdShade.Shader(stage.GetPrimAtPath(mat.GetPath().AppendChild("Surface")))
    uv = UsdShade.Shader(stage.GetPrimAtPath(mat.GetPath().AppendChild("UV")))
    albedo = UsdShade.Shader(stage.GetPrimAtPath(mat.GetPath().AppendChild("Texture")))
    # Light oak tint is applied in the material; source CC0 maps are unmodified.
    albedo.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(0.8, 0.8, 0.8, 1))
    albedo.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(0.25, 0.23, 0.19, 0))
    maps = {"diff": albedo}
    for suffix in ("rough", "nor_gl"):
        tex = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild(suffix))
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(texture_paths[suffix]))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            uv.ConnectableAPI(), "result"
        )
        maps[suffix] = tex
    maps["rough"].CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(0.3, 0.3, 0.3, 1))
    maps["rough"].CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(0.45, 0.45, 0.45, 0))
    shader.GetInput("roughness").ConnectToSource(maps["rough"].ConnectableAPI(), "r")
    maps["nor_gl"].CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(0.5, 0.5, 2, 1))
    maps["nor_gl"].CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(
        Gf.Vec4f(-0.25, -0.25, -1, 0)
    )
    shader.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
        maps["nor_gl"].ConnectableAPI(), "rgb"
    )
    for tex in maps.values():
        for axis in ("wrapS", "wrapT"):
            tex.CreateInput(axis, Sdf.ValueTypeNames.Token).Set("repeat")
    size = np.array([12.6, 8.1, 0.12])
    ground = UsdGeom.Xform.Define(stage, "/World/Geometry/Ground")
    ground.AddTranslateOp().Set(Gf.Vec3d(0.7, 0.1, -0.065))
    ground.AddScaleOp().Set(Gf.Vec3f(*size))
    collider = box(stage, ground.GetPath().AppendChild("Collider"), (0, 0, 0), (1, 1, 1), mat)
    UsdGeom.Imageable(collider).CreateVisibilityAttr("invisible")
    points = np.array(
        [
            [-0.5, -0.5, -0.5],
            [0.5, -0.5, -0.5],
            [0.5, 0.5, -0.5],
            [-0.5, 0.5, -0.5],
            [-0.5, -0.5, 0.5],
            [0.5, -0.5, 0.5],
            [0.5, 0.5, 0.5],
            [-0.5, 0.5, 0.5],
        ],
        dtype=np.float32,
    )
    faces = np.array(
        [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]],
        dtype=np.int32,
    )
    surface = UsdGeom.Mesh.Define(stage, ground.GetPath().AppendChild("WoodSurface"))
    surface.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
    surface.CreateFaceVertexCountsAttr([4] * 6)
    surface.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.flatten()))
    surface.CreateSubdivisionSchemeAttr("none")
    surface.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
    st = []
    for face in faces:
        corners = points[face] * size
        spans = np.ptp(corners, axis=0)
        axes = [axis for axis in range(3) if spans[axis] > 0.001]
        st.extend(corners[:, axes] / 1.7)
    UsdGeom.PrimvarsAPI(surface).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, "faceVarying"
    ).Set(Vt.Vec2fArray.FromNumpy(np.asarray(st, dtype=np.float32)))
    bind(surface.GetPrim(), mat)


def new_stage(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    # Do not replace the last working scene until construction has completed.
    stage = Usd.Stage.CreateNew(str(path.with_stem(path.stem + ".building")))
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    UsdGeom.Xform.Define(stage, "/World/Geometry")
    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
    dome.CreateIntensityAttr(650)
    dome.CreateColorAttr(Gf.Vec3f(0.86, 0.91, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
    sun.CreateIntensityAttr(1800)
    sun.CreateAngleAttr(12)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(315, 20, 35))
    for name, pos, target in [
        ("OverviewCamera", (10, 12, 14), (0.5, 0.2, 0.4)),
        ("KitchenCamera", (-1.1, 1.2, 2.7), (-3.0, -3.1, 1.1)),
    ]:
        camera = UsdGeom.Camera.Define(stage, f"/World/{name}")
        camera.CreateFocalLengthAttr(23)
        matrix = (
            Gf.Matrix4d()
            .SetLookAt(Gf.Vec3d(*pos), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
            .GetInverse()
        )
        camera.AddTransformOp().Set(matrix)
    return stage


def import_scans(models, output):
    source = ET.parse(models / "environment.sdf").getroot().find("model")
    stage = new_stage(output / "scene.usda")
    wood_ground(stage, output)
    measurements = {}
    records = []
    for link in source.findall("link"):
        mesh_uri = link.find("visual/geometry/mesh/uri")
        if mesh_uri is None:
            continue
        if (link.findtext("pose") or "0 0 0 0 0 0").split() != ["0"] * 6:
            raise ValueError(
                "Source has a nonidentity link pose; update the importer before rebuilding"
            )
        uri = mesh_uri.text.removeprefix("model://")
        model_name = uri.split("/")[0]
        path = models / uri
        data = read_scan(path)
        points, faces = data["points"], data["faces"]
        measurements[model_name] = np.array([points.min(0), points.max(0)]).astype(float).tolist()
        asset_path = output / "assets" / f"{model_name}.usdc"
        asset_path.parent.mkdir(parents=True, exist_ok=True)
        mesh_stage = Usd.Stage.CreateNew(str(asset_path))
        mesh = UsdGeom.Mesh.Define(mesh_stage, "/Scan")
        mesh_stage.SetDefaultPrim(mesh.GetPrim())
        UsdGeom.SetStageUpAxis(mesh_stage, "Z")
        UsdGeom.SetStageMetersPerUnit(mesh_stage, 1.0)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
        mesh.CreateFaceVertexCountsAttr(
            Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32))
        )
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.flatten()))
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get()))
        if "normal" in data:
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(data["normal"]))
            mesh.SetNormalsInterpolation("faceVarying")
        uv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, "faceVarying"
        )
        uv.Set(Vt.Vec2fArray.FromNumpy(data["texcoord"]))
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        # Static exact triangles preserve table clearances, doorways and concavities.
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
        mesh_stage.GetRootLayer().Save()
        mesh_stage = None
        texture_path = output / "textures" / f"{model_name}{data['texture'].suffix}"
        texture_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(data["texture"], texture_path)
        parent = UsdGeom.Xform.Define(stage, f"/World/Geometry/{model_name}")
        prim = stage.DefinePrim(parent.GetPath().AppendChild("Scan"))
        prim.GetReferences().AddReference(relative(asset_path, output))
        mat = material(
            stage, f"Scan_{model_name}", roughness=0.88, texture=relative(texture_path, output)
        )
        bind(prim, mat)
        record = {
            "model": model_name,
            "source": uri,
            "bounds": measurements[model_name],
            "triangles": len(faces),
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        }
        records.append(record)
        print(f"Imported {model_name}: {len(faces):,} triangles", flush=True)
    stage.GetRootLayer().Export(str(output / "scene.usda"))
    (output / "source_manifest.json").write_text(json.dumps({"models": records}, indent=2) + "\n")
    return measurements


def bounds(stage, prim):
    bound = (
        UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        .ComputeWorldBound(prim)
        .ComputeAlignedRange()
    )
    return np.array([bound.GetMin(), bound.GetMax()])


def anchor_articulation(stage, parent):
    roots = [p for p in Usd.PrimRange(parent) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(roots) != 1:
        raise ValueError(f"Expected one articulation in {parent.GetPath()}, got {len(roots)}")
    root = roots[0]
    root.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    joint = UsdPhysics.FixedJoint.Define(stage, parent.GetPath().AppendChild("WorldAnchor"))
    joint.CreateBody1Rel().SetTargets([root.GetPath()])
    world = UsdGeom.XformCache().GetLocalToWorldTransform(root)
    joint.CreateLocalPos0Attr(Gf.Vec3f(*world.ExtractTranslation()))
    quat = world.ExtractRotationQuat()
    joint.CreateLocalRot0Attr(Gf.Quatf(quat.GetReal(), Gf.Vec3f(*quat.GetImaginary())))
    UsdPhysics.ArticulationRootAPI.Apply(joint.GetPrim())
    return root


def add_grasp_handle(stage, appliance, settings):
    """Attach a U-shaped collision handle directly to the moving door body."""
    hinges = [p for p in Usd.PrimRange(appliance) if p.IsA(UsdPhysics.RevoluteJoint)]
    if len(hinges) != 1:
        raise ValueError(f"Expected one door hinge in {appliance.GetPath()}")
    joint = UsdPhysics.Joint(hinges[0])
    door = stage.GetPrimAtPath(joint.GetBody0Rel().GetTargets()[0])
    door_bounds = bounds(stage, door)
    hinge = (
        UsdGeom.XformCache()
        .GetLocalToWorldTransform(door)
        .Transform(joint.GetLocalPos0Attr().Get())
    )
    # Place the pull at the latch edge, opposite the hinge.
    left, right = door_bounds[:, 0]
    x = (
        left + settings["edge_inset"]
        if abs(hinge[0] - right) < abs(hinge[0] - left)
        else right - settings["edge_inset"]
    )
    face_y = door_bounds[1, 1]
    radius, gap = settings["radius"], settings["clearance"]
    position = Gf.Vec3d(x, face_y + gap + radius, settings["height"])

    old_handles = [
        p
        for p in Usd.PrimRange(appliance)
        if p.HasAPI(UsdPhysics.RigidBodyAPI) and "handle" in p.GetName().lower()
    ]
    old_paths = {p.GetPath() for p in old_handles}
    for prim in Usd.PrimRange(appliance):
        filtered = prim.GetRelationship("physics:filteredPairs")
        if filtered:
            targets = filtered.GetTargets()
            kept = [target for target in targets if target not in old_paths]
            if targets != kept:
                filtered.SetTargets(kept)
        if prim.IsA(UsdPhysics.Joint):
            link = UsdPhysics.Joint(prim)
            if old_paths.intersection(
                link.GetBody0Rel().GetTargets() + link.GetBody1Rel().GetTargets()
            ):
                prim.SetActive(False)
    for prim in old_handles:
        prim.SetActive(False)

    root = UsdGeom.Xform.Define(stage, door.GetPath().AppendChild("GraspHandle"))
    world_to_body = UsdGeom.XformCache().GetLocalToWorldTransform(door).GetInverse()
    root.AddTransformOp().Set(Gf.Matrix4d().SetTranslate(position) * world_to_body)
    mat = material(stage, "GraspHandleMetal", (0.22, 0.23, 0.24), roughness=0.27, metallic=0.85)
    contact = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    contact.CreateStaticFrictionAttr(0.9)
    contact.CreateDynamicFrictionAttr(0.8)
    contact.CreateRestitutionAttr(0)
    bar = UsdGeom.Capsule.Define(stage, root.GetPath().AppendChild("Bar"))
    bar.CreateAxisAttr("Z")
    bar.CreateRadiusAttr(radius)
    bar.CreateHeightAttr(settings["grip_length"])
    UsdPhysics.CollisionAPI.Apply(bar.GetPrim())
    bind(bar.GetPrim(), mat)
    for name, z in (
        ("Bottom", -settings["grip_length"] / 2),
        ("Top", settings["grip_length"] / 2),
    ):
        for part, y, depth, r in (
            ("Standoff", -(gap + radius) / 2, gap + radius + 0.012, radius),
            ("Mount", -(gap + radius) + 0.002, 0.012, radius * 1.7),
        ):
            cylinder = UsdGeom.Cylinder.Define(stage, root.GetPath().AppendChild(name + part))
            cylinder.CreateAxisAttr("Y")
            cylinder.CreateRadiusAttr(r)
            cylinder.CreateHeightAttr(depth)
            cylinder.AddTranslateOp().Set(Gf.Vec3d(0, y, z))
            UsdPhysics.CollisionAPI.Apply(cylinder.GetPrim())
            bind(cylinder.GetPrim(), mat)
    return {
        **settings,
        "door_body": str(door.GetPath()),
        "bar": str(bar.GetPath()),
        "door_front_y": float(face_y),
        "center": list(position),
        "replaced_native_handles": [str(path) for path in old_paths],
    }


def place_asset(stage, output, spec, target):
    asset_name = spec["asset"]
    source = ROOT / "src/asset/usd/molmospaces/objects/thor" / asset_name
    if not (source / f"{asset_name}.usda").is_file():
        raise FileNotFoundError(f"Missing {asset_name}; run scripts/build_rls_scenes.sh")
    dest = output / "assets" / "thor" / asset_name

    def copy_asset_file(src, dst):
        # ResourceManager makes cached files read-only. Rebuilding must remain
        # idempotent without changing permissions on the original dataset.
        dst = Path(dst)
        if dst.exists():
            if Path(src).read_bytes() == dst.read_bytes():
                return str(dst)
            dst.chmod(dst.stat().st_mode | 0o200)
        return shutil.copy2(src, dst)

    shutil.copytree(source, dest, dirs_exist_ok=True, copy_function=copy_asset_file)
    parent = UsdGeom.Xform.Define(stage, f"/World/Geometry/{spec['name']}")
    scale_op = parent.AddScaleOp()
    translate_op = parent.AddTranslateOp(opSuffix="origin")
    # Use a separate positioning parent, so translation is in world metres.
    parent.ClearXformOpOrder()
    world_position = parent.AddTranslateOp(opSuffix="position")
    parent.SetXformOpOrder([world_position, scale_op, translate_op])
    rotation = UsdGeom.Xform.Define(stage, parent.GetPath().AppendChild("Orientation"))
    rotation.AddRotateXYZOp().Set(Gf.Vec3f(*spec["rotation"]))
    prim = stage.DefinePrim(rotation.GetPath().AppendChild("Asset"))
    prim.GetReferences().AddReference(relative(dest / f"{asset_name}.usda", output))
    # Source extentsHint is authored before Unity-to-Z-up conversion. Compute
    # from real geometry rather than a potentially stale model extents hint.
    original = bounds(stage, prim)
    target = np.asarray(target, dtype=float)
    dims = target[1] - target[0]
    ratio = dims / (original[1] - original[0])
    world_position.Set(Gf.Vec3d(*target[0]))
    scale_op.Set(Gf.Vec3f(*ratio))
    translate_op.Set(Gf.Vec3d(*(-original[0])))
    if spec.get("articulated"):
        anchor_articulation(stage, parent.GetPrim())
        for p in Usd.PrimRange(parent.GetPrim()):
            if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint):
                drive_name = "angular" if p.IsA(UsdPhysics.RevoluteJoint) else "linear"
                drive = UsdPhysics.DriveAPI.Apply(p, drive_name)
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(0)
                drive.CreateDampingAttr(0.15 if drive_name == "angular" else 8)
                drive.CreateTargetVelocityAttr(0)
                drive.CreateMaxForceAttr(4 if drive_name == "angular" else 30)
    else:
        for p in Usd.PrimRange(parent.GetPrim()):
            if p.IsA(UsdPhysics.Joint):
                p.SetActive(False)
            for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.ArticulationRootAPI):
                if p.HasAPI(api):
                    p.RemoveAPI(api)
    actual = bounds(stage, prim)
    if not np.allclose(target, actual, atol=0.003):
        raise RuntimeError(f"Placement mismatch for {spec['name']}: {actual} vs {target}")
    handle = (
        add_grasp_handle(stage, parent.GetPrim(), spec["handle"]) if spec.get("handle") else None
    )
    return {
        "name": spec["name"],
        "asset": asset_name,
        "bounds": actual.tolist(),
        "target_bounds": target.tolist(),
        "articulated": spec.get("articulated", False),
        "handle": handle,
    }


def cut_scan_appliances(path, cutouts):
    """Remove appliance triangles from both visual and static collision geometry.

    Keep every original point and all face-varying data on retained triangles.
    A triangle is removed only when its centroid is inside a configured cutout;
    surrounding cabinet/wall geometry remains in the original scanned mesh.
    """
    stage = Usd.Stage.Open(str(path))
    mesh = UsdGeom.Mesh(stage.GetDefaultPrim())
    points = np.asarray(mesh.GetPointsAttr().Get())
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    if not (counts == 3).all():
        raise ValueError(f"Expected a triangulated source scan: {path}")
    faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    centers = points[faces].mean(axis=1)
    keep = np.ones(len(faces), dtype=bool)
    records = []
    for cutout in cutouts:
        lo, hi = np.asarray(cutout["bounds"])
        remove = ((centers >= lo) & (centers <= hi)).all(axis=1)
        if not remove.any():
            raise ValueError(f"Appliance cutout selected no triangles: {cutout['name']}")
        records.append({**cutout, "removed_triangles": int(remove.sum())})
        keep &= ~remove
    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(counts[keep].copy()))
    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(faces[keep].flatten()))
    if mesh.GetNormalsAttr().HasAuthoredValueOpinion():
        if mesh.GetNormalsInterpolation() != "faceVarying":
            raise ValueError("Expected face-varying scan normals")
        normals = np.asarray(mesh.GetNormalsAttr().Get()).reshape(-1, 3, 3)
        mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(normals[keep].reshape(-1, 3)))
    uv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
    if uv.GetInterpolation() != "faceVarying" or uv.IsIndexed():
        raise ValueError("Expected unindexed face-varying scan UVs")
    values = np.asarray(uv.Get()).reshape(-1, 3, 2)
    uv.Set(Vt.Vec2fArray.FromNumpy(values[keep].reshape(-1, 2)))
    stage.GetRootLayer().Save()
    return {
        "cutouts": records,
        "original_triangles": len(faces),
        "retained_triangles": int(keep.sum()),
        "retained_indices_sha256": hashlib.sha256(faces[keep].tobytes()).hexdigest(),
    }


def build_appliance_variant(output, layout):
    """Keep the scanned room and replace only the two requested appliances."""
    source = OUTPUT_ROOT / "rls"
    output.mkdir(parents=True, exist_ok=True)
    # Copy rather than reference the original kitchen mesh so cutting rls2
    # cannot change rls. The remaining scan assets and textures are byte copies.
    for directory in ("assets", "textures"):
        shutil.copytree(source / directory, output / directory, dirs_exist_ok=True)
    source_stage = Usd.Stage.Open(str(source / "scene.usda"))
    working_path = output / "scene.building.usda"
    source_stage.GetRootLayer().Export(str(working_path))
    edits = {}
    for model in sorted({item["source_model"] for item in layout["scan_cutouts"]}):
        cutouts = [item for item in layout["scan_cutouts"] if item["source_model"] == model]
        edits[model] = cut_scan_appliances(output / "assets" / f"{model}.usdc", cutouts)
    stage = Usd.Stage.Open(str(working_path))
    for repair in layout.get("scan_repairs", []):
        lo, hi = np.asarray(repair["bounds"])
        mat = material(stage, repair["name"], color=repair["color"], roughness=0.88)
        box(
            stage,
            f"/World/Geometry/open_kitchen/ApplianceCutoutRepairs/{repair['name']}",
            (lo + hi) / 2,
            hi - lo,
            mat,
        )
    records = [place_asset(stage, output, spec, spec["bounds"]) for spec in layout["assets"]]
    stage.GetRootLayer().Export(str(output / "scene.usda"))
    manifest = {
        "layout": layout,
        "placements": records,
        "scan_edits": edits,
        "preserved_models": ["rls_2", "wall", "table", "sofa", "tea_table", "workstation"],
        "asset_source": "allenai/molmospaces isaac objects/thor 20260128",
    }
    (output / "layout_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return stage


def validate(path):
    stage = Usd.Stage.Open(str(path))
    if not stage or not stage.GetDefaultPrim():
        raise RuntimeError(f"Invalid scene: {path}")
    _, _, unresolved = UsdUtils.ComputeAllDependencies(str(path))
    if unresolved:
        raise RuntimeError(f"Unresolved dependencies in {path}: {unresolved[:10]}")
    colliders = sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in stage.Traverse())
    moving = [
        p
        for p in stage.Traverse()
        if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)
    ]
    for p in moving:
        j = UsdPhysics.Joint(p)
        for relation in (j.GetBody0Rel(), j.GetBody1Rel()):
            for target in relation.GetTargets():
                if not stage.GetPrimAtPath(target).HasAPI(UsdPhysics.RigidBodyAPI):
                    raise RuntimeError(f"Invalid joint body {target} in {p.GetPath()}")
    print(
        f"Validated {path.parent.name}: {colliders} colliders, {len(moving)} movable joints, 0 missing dependencies",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=ROOT.parent / "rls-digital-twin")
    parser.add_argument("--variant", choices=("all", "rls", "rls2"), default="all")
    args = parser.parse_args()
    models = (
        args.source_root.expanduser().resolve() / "rls_fetch_ws/src/apps/low_level_planning/models"
    )
    # Start from the source import so the appliance variant inherits the exact
    # scanned geometry, materials, lights, and world coordinates.
    import_scans(models, OUTPUT_ROOT / "rls")
    validate(OUTPUT_ROOT / "rls/scene.usda")
    source_manifest = OUTPUT_ROOT / "rls/source_manifest.json"
    provenance = json.loads(source_manifest.read_text())
    provenance["source_root"] = str(args.source_root.expanduser().resolve())
    revision = subprocess.run(
        ["git", "-C", str(args.source_root), "rev-parse", "HEAD"], capture_output=True, text=True
    )
    provenance["source_commit"] = revision.stdout.strip() if revision.returncode == 0 else None
    provenance["license_note"] = (
        "Source scan licensing is inherited from rls-digital-twin; generated files are local and not redistributed by this repository."
    )
    source_manifest.write_text(json.dumps(provenance, indent=2) + "\n")
    if args.variant != "rls":
        layout = json.loads(LAYOUT_PATH.read_text())
        build_appliance_variant(OUTPUT_ROOT / "rls2", layout)
        validate(OUTPUT_ROOT / "rls2/scene.usda")


if __name__ == "__main__":
    main()
