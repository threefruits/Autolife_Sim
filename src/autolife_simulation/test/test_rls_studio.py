"""Check the bundled RLS room using standalone OpenUSD and NumPy."""

import json
from pathlib import Path
import unittest

try:
    import numpy as np
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils
except ImportError:
    Usd = None


ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "src/autolife_simulation/config/rls.json"
# Limits are in degrees for the hinges and metres for the drawer.
LIMITS = {
    "CabinetLeft": ("Z", -96),
    "CabinetRight": ("Z", 96),
    "Fridge": ("Z", 88),
    "Microwave": ("Z", -98),
    "Dishwasher": ("X", 77),
    "Washer": ("Y", -100),
    "DetergentDrawer": ("Z", 0.16),
}


@unittest.skipIf(Usd is None, "Requires standalone OpenUSD and NumPy")
class StudioTest(unittest.TestCase):
    """Exercise the same stage selected by the rls alias."""

    @classmethod
    def setUpClass(cls):
        cls.config = json.loads(CONFIG.read_text(encoding="utf8"))
        scene = cls.config["scene"]
        cls.folder = ROOT / cls.config["asset_root"] / "scenes" / scene["source"] / scene["directory"]
        cls.file = cls.folder / scene["entrypoint"]
        cls.stage = Usd.Stage.Open(str(cls.file))

    def test_portable_room(self):
        layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(self.file))
        self.assertFalse(unresolved)
        self.assertGreaterEqual(len(layers), 33)
        self.assertGreaterEqual(len(assets), 17)
        for path in [layer.realPath for layer in layers] + list(assets):
            self.assertTrue(Path(path).resolve().is_relative_to(self.folder.resolve()), path)
        self.assertFalse(self.stage.GetPrimAtPath("/World/autolife"))
        for name in ("OverviewCamera", "KitchenCamera", "LoungeCamera"):
            self.assertTrue(self.stage.GetPrimAtPath("/World/" + name).IsA(UsdGeom.Camera))

    def test_planner_frame_and_static_colliders(self):
        self.assertEqual(UsdGeom.GetStageMetersPerUnit(self.stage), 1)
        self.assertEqual(UsdGeom.GetStageUpAxis(self.stage), "Z")
        x, y, z = self.config["robot_spawn"]["position"]
        self.assertEqual((x, y), (0, 0))
        robot = Usd.Stage.Open(str(ROOT / "src/asset/usd/autolife/autolife.usd"))
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        wheels = bounds.ComputeWorldBound(robot.GetDefaultPrim()).ComputeAlignedRange()
        self.assertAlmostEqual(wheels.GetMin()[2] + z, 0, delta=0.001)
        floor = self.stage.GetPrimAtPath("/World/Ground")
        self.assertTrue(floor.HasAPI(UsdPhysics.CollisionAPI))
        top = UsdGeom.XformCache().GetLocalToWorldTransform(floor).Transform((0, 0, 0.5))
        self.assertAlmostEqual(top[2], 0)
        for name in ("Architecture", "Kitchen", "Furnishings", "Annex"):
            mesh = self.stage.GetPrimAtPath(f"/World/Geometry/{name}/Collision")
            self.assertTrue(mesh.HasAPI(UsdPhysics.CollisionAPI))
            self.assertFalse(mesh.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(UsdPhysics.MeshCollisionAPI(mesh).GetApproximationAttr().Get(), "none")

    def test_individual_furniture(self):
        folder = self.folder / "furniture"
        items = self.stage.GetPrimAtPath("/World/Furniture").GetChildren()
        self.assertEqual(len(items), 20)
        self.assertEqual({p.GetName() for p in items if p.GetName().endswith("Table")},
                         {"CoffeeTable", "SideTable", "FoldingTable"})
        self.assertEqual(sum("Chair" in p.GetName() for p in items), 16)
        self.assertTrue(self.stage.GetPrimAtPath("/World/Furniture/Stool"))
        for prim in items:
            name = prim.GetName()
            with self.subTest(name=name):
                asset = folder / (name + ".usdc")
                layers, textures, missing = UsdUtils.ComputeAllDependencies(str(asset))
                self.assertFalse(missing)
                self.assertEqual(len(layers), 1)
                self.assertTrue(all(Path(t).resolve().is_relative_to(folder.resolve())
                                    for t in textures))
                self.assertIn(asset.resolve(), {Path(s.layer.realPath).resolve()
                                               for s in prim.GetPrimStack() if s.layer.realPath})
                bodies = [p for p in prim.GetChildren() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
                if name == "CoffeeTable":
                    self.assertFalse(any(p.HasAPI(UsdPhysics.RigidBodyAPI)
                                         for p in Usd.PrimRange(prim)))
                    top = prim.GetChild("Body").GetChild("Top")
                    self.assertTrue(top.HasAPI(UsdPhysics.CollisionAPI))
                    continue
                swivel = name in ("SwivelChair01", "SwivelChair02")
                self.assertEqual({p.GetName() for p in bodies},
                                 {"Base", "Seat"} if swivel else {"Body"})
                for body in bodies:
                    api = UsdPhysics.RigidBodyAPI(body)
                    self.assertTrue(api.GetRigidBodyEnabledAttr().Get())
                    self.assertFalse(api.GetKinematicEnabledAttr().Get())
                    self.assertGreater(UsdPhysics.MassAPI(body).GetMassAttr().Get(), 0)
                    self.assertFalse(UsdGeom.Xformable(body).TransformMightBeTimeVarying())
                    self.assertTrue(any(p.HasAPI(UsdPhysics.CollisionAPI)
                                        for p in body.GetChildren()))
                joints = [p for p in Usd.PrimRange(prim) if p.IsA(UsdPhysics.Joint)]
                self.assertEqual(len(joints), int(swivel))
                if swivel:
                    joint = UsdPhysics.RevoluteJoint(prim.GetChild("Swivel"))
                    self.assertEqual(joint.GetAxisAttr().Get(), "Z")
                    self.assertEqual(joint.GetBody0Rel().GetTargets(), [prim.GetChild("Base").GetPath()])
                    self.assertEqual(joint.GetBody1Rel().GetTargets(), [prim.GetChild("Seat").GetPath()])
                    self.assertTrue(np.isneginf(joint.GetLowerLimitAttr().Get()))
                    self.assertTrue(np.isposinf(joint.GetUpperLimitAttr().Get()))
                    drive = UsdPhysics.DriveAPI.Get(joints[0], "angular")
                    self.assertEqual(drive.GetStiffnessAttr().Get(), 0)
                    self.assertEqual(drive.GetTargetVelocityAttr().Get(), 0)

    def test_passive_joints_at_closed_pose(self):
        mechanisms = self.stage.GetPrimAtPath("/World/Geometry")
        joints = {p.GetParent().GetName(): p for p in Usd.PrimRange(mechanisms)
                  if p.IsA(UsdPhysics.Joint)}
        self.assertEqual(set(joints), set(LIMITS))
        for name, (axis, limit) in LIMITS.items():
            with self.subTest(name=name):
                prim = joints[name]
                slide = name == "DetergentDrawer"
                schema = UsdPhysics.PrismaticJoint if slide else UsdPhysics.RevoluteJoint
                self.assertTrue(prim.IsA(schema))
                joint = schema(prim)
                self.assertEqual(joint.GetAxisAttr().Get(), axis)
                self.assertAlmostEqual(joint.GetLowerLimitAttr().Get(), min(limit, 0))
                self.assertAlmostEqual(joint.GetUpperLimitAttr().Get(), max(limit, 0))
                self.assertFalse(joint.GetBody0Rel().GetTargets())
                body = self.stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0])
                self.assertTrue(body.HasAPI(UsdPhysics.RigidBodyAPI))
                self.assertGreater(UsdPhysics.MassAPI(body).GetMassAttr().Get(), 0)
                self.assertTrue(any(p.HasAPI(UsdPhysics.CollisionAPI) for p in body.GetChildren()))
                self.assertFalse(UsdGeom.Xformable(body).TransformMightBeTimeVarying())
                pose = UsdGeom.XformCache().GetLocalToWorldTransform(body)
                np.testing.assert_allclose(
                    pose.Transform(joint.GetLocalPos1Attr().Get()),
                    joint.GetLocalPos0Attr().Get(), atol=1e-5,
                )
                drive = UsdPhysics.DriveAPI.Get(prim, "linear" if slide else "angular")
                self.assertEqual(drive.GetStiffnessAttr().Get(), 0)
                self.assertGreater(drive.GetDampingAttr().Get(), 0)

    def test_cupboard_hinges_outside_and_handles_swing_into_room(self):
        cache = UsdGeom.XformCache()
        for name in ("CabinetLeft", "CabinetRight"):
            body = self.stage.GetPrimAtPath(f"/World/Geometry/{name}/Body")
            bar = body.GetChild("Handle")
            self.assertTrue(bar.HasAPI(UsdPhysics.CollisionAPI))
            pivot = cache.GetLocalToWorldTransform(body)
            center = cache.GetLocalToWorldTransform(bar).ExtractTranslation()
            relative = pivot.GetInverse().Transform(center)
            # In the kitchen, +Y points from the countertop out into the room.
            a = np.radians(LIMITS[name][1])
            end = pivot.Transform((
                relative[0] * np.cos(a) - relative[1] * np.sin(a),
                relative[0] * np.sin(a) + relative[1] * np.cos(a),
                relative[2],
            ))
            self.assertGreater(end[1] - center[1], 0.15)
            self.assertGreater((pivot.ExtractTranslation()[0] - center[0])
                               * (1 if name == "CabinetLeft" else -1), 0.2)


if __name__ == "__main__":
    unittest.main()
