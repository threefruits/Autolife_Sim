"""Integration checks for generated RLS assets, using the isolated build Python."""

import json
from pathlib import Path
import unittest

try:
    import numpy as np
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics
except ImportError:
    Usd = None


ROOT = Path(__file__).resolve().parents[3] / "src/asset/usd/scenes/local"


@unittest.skipIf(
    Usd is None or not (ROOT / "rls2/scene.usda").is_file(),
    "Build the RLS scenes and run with .cache/rls-build-env/bin/python",
)
class RlsAssetsTest(unittest.TestCase):
    """Check import fidelity and physically meaningful reconstruction geometry."""

    def test_scan_bounds_and_triangle_counts_match_source(self):
        stage = Usd.Stage.Open(str(ROOT / "rls/scene.usda"))
        manifest = json.loads((ROOT / "rls/source_manifest.json").read_text())
        self.assertEqual(len(manifest["models"]), 7)
        for model in manifest["models"]:
            prim = stage.GetPrimAtPath(f"/World/Geometry/{model['model']}/Scan")
            mesh = UsdGeom.Mesh(prim)
            self.assertEqual(len(mesh.GetFaceVertexCountsAttr().Get()), model["triangles"])
            points = np.asarray(mesh.GetPointsAttr().Get())
            np.testing.assert_allclose([points.min(0), points.max(0)], model["bounds"], atol=1e-5)
            self.assertTrue(prim.HasAPI(UsdPhysics.CollisionAPI))
            self.assertFalse(prim.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(
                UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get(), "none"
            )

    def test_replacement_footprints_match_measurements(self):
        manifest = json.loads((ROOT / "rls2/layout_manifest.json").read_text())
        self.assertEqual(
            {item["name"] for item in manifest["placements"]}, {"Fridge", "Microwave"}
        )
        for item in manifest["placements"]:
            np.testing.assert_allclose(item["bounds"], item["target_bounds"], atol=0.003)

    def test_joint_anchors_and_bodies_are_valid(self):
        stage = Usd.Stage.Open(str(ROOT / "rls2/scene.usda"))
        cache = UsdGeom.XformCache()
        hinges = slides = 0
        for prim in stage.Traverse():
            if not prim.IsA(UsdPhysics.Joint):
                continue
            joint = UsdPhysics.Joint(prim)
            anchors = []
            for relation, attribute in (
                (joint.GetBody0Rel(), joint.GetLocalPos0Attr()),
                (joint.GetBody1Rel(), joint.GetLocalPos1Attr()),
            ):
                targets = relation.GetTargets()
                point = attribute.Get()
                if targets:
                    body = stage.GetPrimAtPath(targets[0])
                    self.assertTrue(body.HasAPI(UsdPhysics.RigidBodyAPI), str(targets[0]))
                    point = cache.GetLocalToWorldTransform(body).Transform(point)
                anchors.append(point)
            np.testing.assert_allclose(
                anchors[0], anchors[1], atol=0.001, err_msg=str(prim.GetPath())
            )
            hinges += prim.IsA(UsdPhysics.RevoluteJoint)
            slides += prim.IsA(UsdPhysics.PrismaticJoint)
        self.assertEqual(hinges, 2)
        self.assertEqual(slides, 3)

    def test_handles_are_graspable_and_attached_to_doors(self):
        stage = Usd.Stage.Open(str(ROOT / "rls2/scene.usda"))
        manifest = json.loads((ROOT / "rls2/layout_manifest.json").read_text())
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        for item in manifest["placements"]:
            handle = item["handle"]
            bar = stage.GetPrimAtPath(handle["bar"])
            self.assertTrue(bar.IsA(UsdGeom.Capsule))
            self.assertTrue(bar.HasAPI(UsdPhysics.CollisionAPI))
            self.assertFalse(bar.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(bar.GetParent().GetParent().GetPath(), Sdf.Path(handle["door_body"]))
            self.assertTrue(bar.GetParent().GetParent().HasAPI(UsdPhysics.RigidBodyAPI))
            extent = cache.ComputeWorldBound(bar).ComputeAlignedRange()
            self.assertAlmostEqual(
                extent.GetMin()[1] - handle["door_front_y"], handle["clearance"], places=4
            )
            self.assertAlmostEqual(
                extent.GetSize()[2], handle["grip_length"] + 2 * handle["radius"], places=4
            )
            self.assertEqual(len(bar.GetParent().GetChildren()), 5)
            for path in handle["replaced_native_handles"]:
                self.assertFalse(stage.GetPrimAtPath(path).IsActive())

    def test_both_scenes_have_wood_floor_and_original_ground_collision(self):
        for scene in ("rls", "rls2"):
            stage = Usd.Stage.Open(str(ROOT / scene / "scene.usda"))
            collider = stage.GetPrimAtPath("/World/Geometry/Ground/Collider")
            self.assertTrue(collider.IsA(UsdGeom.Cube))
            self.assertTrue(collider.HasAPI(UsdPhysics.CollisionAPI))
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default"], False, True)
            extent = cache.ComputeWorldBound(collider).ComputeAlignedRange()
            np.testing.assert_allclose(extent.GetMin(), [-5.6, -3.95, -0.125], atol=1e-5)
            np.testing.assert_allclose(extent.GetMax(), [7, 4.15, -0.005], atol=1e-5)
            surface = stage.GetPrimAtPath("/World/Geometry/Ground/WoodSurface")
            self.assertTrue(surface.IsA(UsdGeom.Mesh))
            self.assertFalse(surface.HasAPI(UsdPhysics.CollisionAPI))
            texture = stage.GetPrimAtPath("/World/Looks/Floor/Texture")
            self.assertIn(
                "laminate_floor_02_diff_1k.jpg", texture.GetAttribute("inputs:file").Get().path
            )
            self.assertEqual(texture.GetAttribute("inputs:wrapS").Get(), "repeat")

    def test_only_appliances_change(self):
        original = Usd.Stage.Open(str(ROOT / "rls/scene.usda"))
        hybrid = Usd.Stage.Open(str(ROOT / "rls2/scene.usda"))
        source_children = {
            p.GetName() for p in original.GetPrimAtPath("/World/Geometry").GetChildren()
        }
        hybrid_children = {
            p.GetName() for p in hybrid.GetPrimAtPath("/World/Geometry").GetChildren()
        }
        self.assertEqual(hybrid_children, source_children | {"Fridge", "Microwave"})
        manifest = json.loads((ROOT / "rls2/layout_manifest.json").read_text())
        for model in manifest["preserved_models"]:
            for directory, suffix in [("assets", ".usdc"), ("textures", ".png")]:
                name = model + suffix
                self.assertEqual(
                    (ROOT / "rls" / directory / name).read_bytes(),
                    (ROOT / "rls2" / directory / name).read_bytes(),
                    name,
                )
        for prim in Usd.PrimRange(original.GetPrimAtPath("/World/Lighting")):
            other = hybrid.GetPrimAtPath(prim.GetPath())
            self.assertEqual(prim.GetTypeName(), other.GetTypeName())
            for attr in prim.GetAttributes():
                self.assertEqual(attr.Get(), other.GetAttribute(attr.GetName()).Get())
        for prim in Usd.PrimRange(original.GetPrimAtPath("/World/Looks")):
            other = hybrid.GetPrimAtPath(prim.GetPath())
            for attr in prim.GetAttributes():
                expected = attr.Get()
                actual = other.GetAttribute(attr.GetName()).Get()
                if isinstance(expected, Sdf.AssetPath):
                    self.assertEqual(expected.path, actual.path)
                else:
                    self.assertEqual(expected, actual)

    def test_kitchen_preserves_every_triangle_outside_cutouts(self):
        original = Usd.Stage.Open(str(ROOT / "rls/assets/open_kitchen.usdc"))
        hybrid = Usd.Stage.Open(str(ROOT / "rls2/assets/open_kitchen.usdc"))
        src = UsdGeom.Mesh(original.GetDefaultPrim())
        dst = UsdGeom.Mesh(hybrid.GetDefaultPrim())
        points = np.asarray(src.GetPointsAttr().Get())
        np.testing.assert_array_equal(points, np.asarray(dst.GetPointsAttr().Get()))
        faces = np.asarray(src.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        centers = points[faces].mean(axis=1)
        keep = np.ones(len(faces), dtype=bool)
        manifest = json.loads((ROOT / "rls2/layout_manifest.json").read_text())
        for cutout in manifest["layout"]["scan_cutouts"]:
            lo, hi = np.asarray(cutout["bounds"])
            keep &= ~((centers >= lo) & (centers <= hi)).all(axis=1)
        self.assertGreater(int((~keep).sum()), 0)
        np.testing.assert_array_equal(
            faces[keep].flatten(), np.asarray(dst.GetFaceVertexIndicesAttr().Get())
        )
        normals = np.asarray(src.GetNormalsAttr().Get()).reshape(-1, 3, 3)
        np.testing.assert_array_equal(
            normals[keep].reshape(-1, 3), np.asarray(dst.GetNormalsAttr().Get())
        )
        src_uv = UsdGeom.PrimvarsAPI(src).GetPrimvar("st")
        dst_uv = UsdGeom.PrimvarsAPI(dst).GetPrimvar("st")
        expected = np.asarray(src_uv.Get()).reshape(-1, 3, 2)[keep].reshape(-1, 2)
        np.testing.assert_array_equal(expected, np.asarray(dst_uv.Get()))


if __name__ == "__main__":
    unittest.main()
