#!/usr/bin/env python3
"""Exercise RLS collisions and appliance joints in headless Isaac Sim.

Optionally save actual RTX renders. Changes are in-memory and never saved back
to the scene assets. Run in the activated autolife_sim environment.
"""

import argparse
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-model", choices=("rls", "rls2"), required=True)
    parser.add_argument("--capture-dir", type=Path)
    args = parser.parse_args()
    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "width": 1280, "height": 720})
    context = None
    result = 0
    try:
        import numpy as np
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.utils.stage import open_stage, get_current_stage, is_stage_loading

        root = Path(__file__).resolve().parents[3]
        scene = root / f"src/asset/usd/scenes/local/{args.scene_model}/scene.usda"
        if not open_stage(str(scene)):
            raise RuntimeError(f"Failed to open {scene}")
        while is_stage_loading():
            app.update()
        stage = get_current_stage()
        # Keep all validation edits disposable.
        stage.SetEditTarget(stage.GetSessionLayer())
        context = SimulationContext(
            physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1
        )
        test = UsdGeom.Sphere.Define(stage, "/World/ValidationBall")
        test.CreateRadiusAttr(0.08)
        test.AddTranslateOp().Set(Gf.Vec3d(0, 0, 1))
        UsdPhysics.CollisionAPI.Apply(test.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(test.GetPrim())
        UsdPhysics.MassAPI.Apply(test.GetPrim()).CreateMassAttr(0.1)
        cameras = {}
        if args.capture_dir:
            from isaacsim.sensors.camera import Camera

            args.capture_dir.mkdir(parents=True, exist_ok=True)
            for name in ("OverviewCamera", "KitchenCamera"):
                cameras[name] = Camera(prim_path=f"/World/{name}", resolution=(1280, 720))
        context.reset()
        for camera in cameras.values():
            camera.initialize()
        for _ in range(120):
            context.step(render=bool(cameras))
        world = UsdGeom.XformCache().GetLocalToWorldTransform(test.GetPrim())
        z = world.ExtractTranslation()[2]
        if not 0.04 < z < 0.15:
            raise AssertionError(f"Ground collision failed: ball z={z}")
        print(f"PASS {args.scene_model}: dynamic ball rests on ground at z={z:.3f}", flush=True)
        handle_frames = {}
        if args.scene_model == "rls2":
            import json
            import omni.physx

            manifest = json.loads((scene.parent / "layout_manifest.json").read_text())
            query = omni.physx.get_physx_scene_query_interface()
            cache = UsdGeom.XformCache()
            bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
            for placement in manifest["placements"]:
                handle = placement.get("handle")
                if handle is None:
                    continue
                bar = stage.GetPrimAtPath(handle["bar"])
                body = stage.GetPrimAtPath(handle["door_body"])
                bound = bbox_cache.ComputeWorldBound(bar).ComputeAlignedRange()
                center = bound.GetMidpoint()
                origin = (float(center[0]), float(bound.GetMax()[1] + 0.15), float(center[2]))
                hit = query.raycast_closest(origin, (0, -1, 0), 0.5)
                if not hit["hit"] or str(hit.get("collision")) != handle["bar"]:
                    raise AssertionError(
                        f"Handle collider was not hit for {placement['name']}: {hit}"
                    )
                gap_y = (handle["door_front_y"] + bound.GetMin()[1]) / 2
                gap_hit = query.raycast_closest(
                    (float(center[0] - 0.02), float(gap_y), float(center[2])), (1, 0, 0), 0.04
                )
                if gap_hit["hit"]:
                    raise AssertionError(
                        f"Grasping gap is blocked for {placement['name']}: {gap_hit}"
                    )
                handle_frames[handle["bar"]] = (
                    body,
                    np.asarray(
                        cache.GetLocalToWorldTransform(bar)
                        * cache.GetLocalToWorldTransform(body).GetInverse()
                    ).copy(),
                )
                print(
                    f"PASS {placement['name']}: physical handle collider and clear finger gap",
                    flush=True,
                )

        def capture(suffix):
            if not cameras:
                return
            from PIL import Image

            for _ in range(12):
                context.step(render=True)
            for name, camera in cameras.items():
                rgba = camera.get_rgba()
                if rgba is None or rgba.size == 0:
                    raise RuntimeError(f"Camera {name} did not produce an image")
                output = args.capture_dir / f"{args.scene_model}_{name}_{suffix}.png"
                Image.fromarray(np.asarray(rgba, dtype=np.uint8)).save(output)
                print(f"Saved {output}", flush=True)

        capture("closed")
        if args.scene_model == "rls2":
            tests = []
            for prim in stage.Traverse():
                if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)):
                    continue
                # Test the two replacement appliances and the fridge drawers.
                path = str(prim.GetPath())
                if not any(key in path for key in ("/Fridge/", "/Microwave/")):
                    continue
                angular = prim.IsA(UsdPhysics.RevoluteJoint)
                joint = UsdPhysics.Joint(prim)
                targets = joint.GetBody0Rel().GetTargets() or joint.GetBody1Rel().GetTargets()
                body = stage.GetPrimAtPath(targets[0])
                before = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(body)).copy()
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular" if angular else "linear")
                drive.CreateStiffnessAttr(30 if angular else 300)
                drive.CreateDampingAttr(4 if angular else 40)
                drive.CreateMaxForceAttr(80)
                schema = (
                    UsdPhysics.RevoluteJoint(prim) if angular else UsdPhysics.PrismaticJoint(prim)
                )
                lower = schema.GetLowerLimitAttr().Get()
                upper = schema.GetUpperLimitAttr().Get()
                # Some source hinges open in the negative joint direction.
                target = max(
                    lower, min(upper, -45 if angular and upper <= 0 else (45 if angular else 0.12))
                )
                drive.CreateTargetPositionAttr(target)
                tests.append((path, body, before, angular))
            if len(tests) < 5:
                raise AssertionError(f"Expected fridge and microwave joints, found {len(tests)}")
            for _ in range(360):
                context.step(render=bool(cameras))
            cache = UsdGeom.XformCache()
            for path, (body, before) in handle_frames.items():
                bar = stage.GetPrimAtPath(path)
                relative = np.asarray(
                    cache.GetLocalToWorldTransform(bar)
                    * cache.GetLocalToWorldTransform(body).GetInverse()
                )
                if not np.allclose(before, relative, atol=1e-4):
                    raise AssertionError(f"Handle detached from door: {path}")
                print(f"PASS handle follows moving door: {path}", flush=True)
            failures = []
            for path, body, before, angular in tests:
                after = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(body))
                delta = np.linalg.norm(after - before)
                if not np.isfinite(after).all() or delta < (0.25 if angular else 0.04):
                    failures.append(path)
                    print(f"FAIL movable joint: {path}, transform delta={delta:.3f}", flush=True)
                else:
                    print(f"PASS movable joint: {path}, transform delta={delta:.3f}", flush=True)
            capture("open")
            if failures:
                raise AssertionError(f"Joints did not move: {failures}")
        print(f"PASS {args.scene_model}: all physics checks completed", flush=True)
    except Exception:
        import traceback

        traceback.print_exc()
        result = 1
    finally:
        if context:
            context.stop()
        # Preserve failures through Kit's fast shutdown. Graceful extension
        # teardown can hang with Camera/Replicator on Isaac Sim 5.1.
        import omni.kit.app

        omni.kit.app.get_app().post_quit(result)
        app.close()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
