"""Keep USD articulation and camera poses consistent with the planning URDF."""

import importlib.util
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

try:
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
except ImportError:
    Usd = None


ROOT = Path(__file__).resolve().parents[3]
DESCRIPTION = ROOT / "src/autolife_description/urdf"
ASSETS = ROOT / "src/asset/usd"
SPEC = importlib.util.spec_from_file_location(
    "kinematics_launcher",
    Path(__file__).resolve().parents[1] / "scripts/start_autolife_simulation.py",
)
LAUNCHER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCHER)


def _vector(value):
    return Gf.Vec3d(*map(float, value.split()))


def _frame(rotation, translation):
    result = Gf.Matrix4d().SetRotate(rotation)
    result.SetTranslateOnly(Gf.Vec3d(translation))
    return result


def _urdf_origin(joint):
    origin = joint.find("origin")
    roll, pitch, yaw = map(float, origin.get("rpy", "0 0 0").split())
    rotations = [
        Gf.Rotation(axis, math.degrees(angle)).GetQuat()
        for axis, angle in zip(
            (Gf.Vec3d.XAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.ZAxis()),
            (roll, pitch, yaw),
        )
    ]
    return _frame(
        rotations[2] * rotations[1] * rotations[0],
        _vector(origin.get("xyz", "0 0 0")),
    )


@unittest.skipIf(Usd is None, "Run with USD Python bindings (Isaac Sim or the RLS build env)")
class RobotKinematicsTest(unittest.TestCase):
    """Check signed motion, joint limits, and the mounted camera optical center."""

    @classmethod
    def setUpClass(cls):
        cls.joints = {
            joint.get("name"): joint
            for joint in ET.parse(DESCRIPTION / "autolife.urdf").getroot().findall("joint")
        }

    def test_description_and_xacro_use_current_planning_conventions(self):
        for name, filename in (
            ("Joint_Left_Wrist_Upper", "left_arm.xacro"),
            ("Joint_Waist_Pitch", "torso.xacro"),
        ):
            macro = ET.parse(DESCRIPTION / filename).getroot()[0]
            joint = macro.find(f"joint[@name='${{prefix}}{name}']")
            for tag in ("origin", "axis", "limit"):
                self.assertEqual(joint.find(tag).attrib, self.joints[name].find(tag).attrib)
        self.assertEqual(self.joints["Joint_Left_Wrist_Upper"].find("axis").get("xyz"), "0 0 -1")
        limit = self.joints["Joint_Waist_Pitch"].find("limit")
        self.assertEqual((float(limit.get("lower")), float(limit.get("upper"))), (-2.0, 2.0))

    def test_usd_joint_motion_and_limits_match_urdf(self):
        for asset in (ASSETS / "autolife/autolife.usd", DESCRIPTION / "autolife/autolife.usd"):
            stage = Usd.Stage.OpenMasked(
                str(asset), Usd.StagePopulationMask(["/autolife/joints"])
            )
            self.assertTrue(stage.GetPrimAtPath("/autolife/joints/Joint_Left_Wrist_Upper"))
            for prim in stage.Traverse():
                if not prim.IsA(UsdPhysics.Joint) or prim.GetName() not in self.joints:
                    continue
                urdf_joint = self.joints[prim.GetName()]
                joint = UsdPhysics.Joint(prim)
                frame0 = _frame(joint.GetLocalRot0Attr().Get(), joint.GetLocalPos0Attr().Get())
                frame1 = _frame(joint.GetLocalRot1Attr().Get(), joint.GetLocalPos1Attr().Get())
                origin = _urdf_origin(urdf_joint)
                with self.subTest(asset=asset, joint=prim.GetName()):
                    np.testing.assert_allclose(frame1.GetInverse() * frame0, origin, atol=1e-5)
                    if not prim.IsA(UsdPhysics.RevoluteJoint):
                        continue
                    revolute = UsdPhysics.RevoluteJoint(prim)
                    axis = {"X": Gf.Vec3d.XAxis(), "Y": Gf.Vec3d.YAxis(), "Z": Gf.Vec3d.ZAxis()}[
                        revolute.GetAxisAttr().Get()
                    ]
                    urdf_axis = _vector(urdf_joint.find("axis").get("xyz"))
                    for angle in (-0.3, 0.0, 0.3):
                        motion = Gf.Matrix4d().SetRotate(Gf.Rotation(axis, math.degrees(angle)))
                        expected = Gf.Matrix4d().SetRotate(
                            Gf.Rotation(urdf_axis, math.degrees(angle))
                        ) * origin
                        np.testing.assert_allclose(
                            frame1.GetInverse() * motion * frame0, expected, atol=1e-5,
                            err_msg=f"{prim.GetName()} at {angle} radians",
                        )
                    # PhysX followers use wider limits for the closed-chain
                    # gripper mechanism; the URDF's mimic limits are nominal.
                    if urdf_joint.find("mimic") is not None:
                        continue
                    limits = urdf_joint.find("limit")
                    for attr, key in (
                        (revolute.GetLowerLimitAttr(), "lower"),
                        (revolute.GetUpperLimitAttr(), "upper"),
                    ):
                        self.assertAlmostEqual(
                            attr.Get(), math.degrees(float(limits.get(key))), delta=1e-4
                        )

    def test_forehead_overlay_matches_planning_camera_frame(self):
        stage = Usd.Stage.CreateInMemory()
        robot_path = "/World/autolife"
        LAUNCHER._add_autolife_usd(
            stage, ASSETS / "autolife/autolife.usd", robot_path,
            (1.0, 2.0, 0.05), (1.0, 0.0, 0.0, 0.0),
        )
        relative = LAUNCHER.REALSENSE_SENSOR_RELATIVE_ROOT
        mount_path = f"{robot_path}/{relative}"
        # Isolate the real authored mount from unrelated remote camera/LiDAR
        # assets, then exercise the same payload replacement used at startup.
        source = Sdf.Layer.FindOrOpen(str(ASSETS / "world.usd"))
        with tempfile.TemporaryDirectory() as directory:
            overlay = Sdf.Layer.CreateNew(str(Path(directory) / "overlay.usda"))
            Sdf.CreatePrimInLayer(overlay, Sdf.Path(mount_path).GetParentPath())
            self.assertTrue(Sdf.CopySpec(source, mount_path, overlay, mount_path))
            overlay.GetPrimAtPath(mount_path).payloadList.explicitItems = [
                Sdf.Payload(str(ASSETS / "realsense/d435i/realsense_d435i.usd"))
            ]
            overlay.Save()
            with patch.object(LAUNCHER, "SENSOR_OVERLAY_RELATIVE_ROOTS", [(relative, relative)]):
                counts = LAUNCHER._copy_sensor_overlay(
                    stage, Path(overlay.identifier),
                    ASSETS / "realsense/d435i/realsense_d435i.usd", robot_path,
                )
        self.assertEqual(counts["Camera"], 2)
        camera_link = stage.GetPrimAtPath(f"{robot_path}/Link_Camera_Head_Forehead")
        camera = stage.GetPrimAtPath(f"{mount_path}/camera_color_frame/ColorCamera")
        relative_pose, _ = UsdGeom.XformCache().ComputeRelativeTransform(camera, camera_link)
        # Planning CAD camera +Z is forward and +Y is up; USD cameras use -Z
        # forward and +Y up. The RGB center must coincide with the URDF link.
        expected = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d.YAxis(), 180))
        np.testing.assert_allclose(relative_pose, expected, atol=1e-7)
        # Also compare the baked USD head pose to the full URDF chain, rather
        # than only checking the mount relative to a potentially stale link.
        link = "Link_Camera_Head_Forehead"
        link_pose = Gf.Matrix4d(1)
        by_child = {joint.find("child").get("link"): joint for joint in self.joints.values()}
        while link in by_child:
            joint = by_child[link]
            link_pose = link_pose * _urdf_origin(joint)
            link = joint.find("parent").get("link")
        link_pose = link_pose * Gf.Matrix4d().SetTranslate(Gf.Vec3d(1.0, 2.0, 0.05))
        world_pose = UsdGeom.XformCache().GetLocalToWorldTransform(camera)
        np.testing.assert_allclose(world_pose, expected * link_pose, atol=1e-5)
        for prim in Usd.PrimRange(stage.GetPrimAtPath(mount_path)):
            self.assertFalse(prim.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI))

    def test_local_planning_checkout_agrees_on_physical_joint_kinematics(self):
        planning_root = Path(
            os.environ.get("AUTOLIFE_PLANNING_ROOT", ROOT.parent / "Autolife-Planning")
        )
        path = planning_root / "autolife_planning/resources/robot/autolife/autolife.urdf"
        if not path.is_file():
            self.skipTest("Set AUTOLIFE_PLANNING_ROOT to compare with a planning checkout")
        for planning in ET.parse(path).getroot().findall("joint"):
            name = planning.get("name")
            simulation = self.joints[name]
            with self.subTest(joint=name):
                for tag in ("origin", "parent", "child"):
                    self.assertEqual(planning.find(tag).attrib, simulation.find(tag).attrib)
                if planning.get("type") != "fixed":
                    for tag in ("axis", "limit"):
                        self.assertEqual(planning.find(tag).attrib, simulation.find(tag).attrib)


if __name__ == "__main__":
    unittest.main()
