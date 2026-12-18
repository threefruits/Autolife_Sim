#!/usr/bin/env python3
"""Exercise RLS collisions, movable furniture and appliance joints in headless Isaac Sim.

Optionally save actual RTX renders. Changes are in-memory and never saved back
to the scene assets. Run in the activated autolife_sim environment.
"""

import argparse
import json
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-model", choices=("rls", "rls2"), required=True)
    parser.add_argument("--capture-dir", type=Path)
    args = parser.parse_args()
    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
    from isaacsim import SimulationApp

    from start_autolife_simulation import (
        SCENE_CONFIGS,
        WORKSPACE_ROOT,
        _load_molmospace_config,
        _platform_kit_options,
        _resolve_molmospace_scene_usd,
    )

    app = SimulationApp({
        "headless": True, "width": 1280, "height": 720, **_platform_kit_options()
    })
    context = None
    result = 0
    try:
        import numpy as np
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.utils.stage import open_stage, get_current_stage, is_stage_loading

        config = _load_molmospace_config(SCENE_CONFIGS[args.scene_model])
        scene = _resolve_molmospace_scene_usd(config, WORKSPACE_ROOT / config["asset_root"])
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
        test.CreateVisibilityAttr("invisible")
        test.AddTranslateOp().Set(Gf.Vec3d(0, 0, 1))
        UsdPhysics.CollisionAPI.Apply(test.GetPrim())
        UsdPhysics.RigidBodyAPI.Apply(test.GetPrim())
        UsdPhysics.MassAPI.Apply(test.GetPrim()).CreateMassAttr(0.1)
        cameras = {}
        if args.capture_dir:
            from isaacsim.sensors.camera import Camera

            args.capture_dir.mkdir(parents=True, exist_ok=True)
            names = ["OverviewCamera", "KitchenCamera"]
            if args.scene_model == "rls":
                names.append("LoungeCamera")
            for name in names:
                cameras[name] = Camera(prim_path=f"/World/{name}", resolution=(1280, 720))
        if args.scene_model == "rls":
            furniture = stage.GetPrimAtPath("/World/Furniture").GetChildren()
            bodies = [child for item in furniture for child in item.GetChildren()
                      if child.HasAPI(UsdPhysics.RigidBodyAPI)]
            if len(furniture) != 20 or len(bodies) != 21:
                raise AssertionError("Expected 19 free items and the fixed coffee table")

            def pose(prim):
                return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim))

            initial = {b: pose(b) for b in bodies}
            table = stage.GetPrimAtPath("/World/Furniture/CoffeeTable/Body")
            table_start = pose(table)
            top = pose(table.GetChild("Top"))
            height = top[3, 2] + top[2, 2] / 2
            probe = UsdGeom.Sphere.Define(stage, "/World/TableProbe")
            probe.CreateRadiusAttr(0.05)
            probe.CreateVisibilityAttr("invisible")
            probe.AddTranslateOp().Set(Gf.Vec3d(top[3, 0], top[3, 1], height + 0.3))
            UsdPhysics.CollisionAPI.Apply(probe.GetPrim())
            UsdPhysics.RigidBodyAPI.Apply(probe.GetPrim())
            UsdPhysics.MassAPI.Apply(probe.GetPrim()).CreateMassAttr(1.0)
        context.reset()
        for camera in cameras.values():
            camera.initialize()
        for _ in range(120):
            context.step(render=False)
        world = UsdGeom.XformCache().GetLocalToWorldTransform(test.GetPrim())
        z = world.ExtractTranslation()[2]
        if not 0.04 < z < 0.15:
            raise AssertionError(f"Ground collision failed: ball z={z}")
        print(f"PASS {args.scene_model}: dynamic ball rests on ground at z={z:.3f}", flush=True)
        handle_frames = {}
        if args.scene_model == "rls":
            import omni.physx

            query = omni.physx.get_physx_scene_query_interface()
            cache = UsdGeom.XformCache()
            for name in ("Fridge", "Microwave", "CabinetLeft", "CabinetRight"):
                body = stage.GetPrimAtPath(f"/World/Geometry/{name}/Body")
                bar = body.GetChild("Handle")
                bar_world = cache.GetLocalToWorldTransform(bar)
                center = bar_world.ExtractTranslation()
                origin = (center[0], center[1] + 0.11, center[2])
                hit = query.raycast_closest(origin, (0, -1, 0), 0.18)
                path = str(bar.GetPath())
                if not hit["hit"] or str(hit.get("collision")) != path:
                    raise AssertionError(f"Handle collider missed on {name}: {hit}")
                relative = bar_world * cache.GetLocalToWorldTransform(body).GetInverse()
                handle_frames[path] = (body, np.asarray(relative).copy())
                print(f"PASS handle contact: {name}", flush=True)
        else:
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
        tests = []
        for prim in stage.Traverse():
            if not (prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint)):
                continue
            # In the legacy scan, only exercise the two replacement appliances.
            path = str(prim.GetPath())
            if args.scene_model == "rls" and not path.startswith("/World/Geometry/"):
                continue
            if args.scene_model == "rls2" and not any(key in path for key in ("/Fridge/", "/Microwave/")):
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
            if args.scene_model == "rls":
                target = (lower if upper <= 0 else upper) * 0.95
            drive.CreateTargetPositionAttr(target)
            tests.append((path, body, before, angular, drive, target, schema.GetAxisAttr().Get()))
        if args.scene_model == "rls" and len(tests) != 7:
            raise AssertionError(f"Expected seven studio mechanisms, found {len(tests)}")
        if len(tests) < 5:
            raise AssertionError(f"Expected fridge and microwave joints, found {len(tests)}")
        for _ in range(360):
            context.step(render=False)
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
        for path, body, before, angular, drive, target, axis in tests:
            after = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(body))
            delta = np.linalg.norm(after - before)
            if args.scene_model == "rls":
                # USD matrices act on row vectors. Measure travel in the closed
                # body frame so a reversed hinge fails even if its mesh moves.
                relative = after @ np.linalg.inv(before)
                i = "XYZ".index(axis)
                j, k = (i + 1) % 3, (i + 2) % 3
                travel = (np.degrees(np.arctan2(relative[j, k], relative[j, j]))
                          if angular else relative[3, i])
                print(f"{path}: travel={travel:.4f}, target={target:.4f}", flush=True)
                if not (0.80 < travel / target < 1.10):
                    failures.append(path)
                    continue
            if not np.isfinite(after).all() or delta < (0.25 if angular else 0.04):
                failures.append(path)
                print(f"FAIL movable joint: {path}, transform delta={delta:.3f}", flush=True)
            else:
                print(f"PASS movable joint: {path}, transform delta={delta:.3f}", flush=True)
        capture("open")
        if failures:
            raise AssertionError(f"Joints did not move: {failures}")
        if args.scene_model == "rls":
            for _, _, _, _, drive, _, _ in tests:
                drive.GetTargetPositionAttr().Set(0)
            for _ in range(360):
                context.step(render=False)
            cache = UsdGeom.XformCache()
            for path, body, before, angular, *_ in tests:
                after = np.asarray(cache.GetLocalToWorldTransform(body))
                if not np.allclose(after, before, atol=0.035 if angular else 0.008):
                    raise AssertionError(f"Failed to close {path}: delta={np.linalg.norm(after - before)}")
            print("PASS all seven mechanisms closed again", flush=True)

            if (not np.allclose(pose(table), table_start, atol=1e-6)
                    or table.HasAPI(UsdPhysics.RigidBodyAPI)
                    or not abs(pose(probe.GetPrim())[3, 2] - height - 0.05) < 0.002):
                raise AssertionError("Coffee table moved or failed to support the probe")
            print("PASS fixed coffee table supported a 1 kg test sphere", flush=True)
            # Test furniture after capture so motion never affects the kitchen checks.
            settled = {b: pose(b) for b in bodies}
            for body in bodies:
                m = settled[body]
                drift = np.linalg.norm(m[3, :3] - initial[body][3, :3])
                if not np.isfinite(m).all() or drift > 0.01 or m[2, 2] < 0.999:
                    raise AssertionError(f"Unstable initial furniture pose: {body.GetPath()}")
                UsdPhysics.RigidBodyAPI(body).CreateVelocityAttr().Set(Gf.Vec3f(0, 0, 0.7))
            for _ in range(9):
                context.step(render=False)
            for body in bodies:
                dz = pose(body)[3, 2] - settled[body][3, 2]
                if not 0.01 < dz < 0.04:
                    raise AssertionError(f"Blocked furniture: {body.GetPath()}, lift={dz}")
            for _ in range(240):
                context.step(render=False)
            for body in bodies:
                if not abs(pose(body)[3, 2] - settled[body][3, 2]) < 0.005:
                    raise AssertionError(f"Did not settle after lift: {body.GetPath()}")
            print("PASS 19 furniture assets settled, lifted and landed (21 rigid bodies)", flush=True)

            for name in ("SwivelChair01", "SwivelChair02"):
                chair = stage.GetPrimAtPath("/World/Furniture/" + name)
                base, seat = chair.GetChild("Base"), chair.GetChild("Seat")
                bearing = UsdPhysics.RevoluteJoint(chair.GetChild("Swivel"))
                before = pose(seat) @ np.linalg.inv(pose(base))
                UsdPhysics.RigidBodyAPI(seat).CreateAngularVelocityAttr().Set(Gf.Vec3f(0, 0, 160))
                for _ in range(120):
                    context.step(render=False)
                relative = pose(seat) @ np.linalg.inv(pose(base))
                delta = relative @ np.linalg.inv(before)
                angle = np.degrees(np.arctan2(delta[0, 1], delta[0, 0]))
                pivot = np.array([*bearing.GetLocalPos1Attr().Get(), 1]) @ relative
                gap = np.linalg.norm(pivot[:3] - np.asarray(bearing.GetLocalPos0Attr().Get()))
                if not (angle > 20 and gap < 0.002 and delta[2, 2] > 0.999):
                    raise AssertionError(f"Swivel failed: {name}, yaw={angle}, gap={gap}")
                print(f"PASS {name} turned {angle:.1f} degrees relative to its base", flush=True)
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
