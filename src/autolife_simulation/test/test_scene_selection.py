"""Scene selection must work before importing any Isaac Sim modules."""

import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/start_autolife_simulation.py"
SPEC = importlib.util.spec_from_file_location("autolife_scene_launcher", SCRIPT)
LAUNCHER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCHER)


class MouseDragRestartTest(unittest.TestCase):
    """The drag helper must use the articulation belonging to the current playback."""

    def setUp(self):
        helper = LAUNCHER._MouseDragBasePoseRetargeter
        self.drag = helper.__new__(helper)
        self.drag._context = Mock()
        self.drag._context.is_playing.return_value = True
        self.drag._robot = Mock(handles_initialized=False)
        self.drag._np = Mock()
        self.drag._input = Mock()
        self.drag._was_dragging = True
        self.drag._last_targets = object()
        self.drag._joint_indices = object()

    def test_stopped_or_warming_up_discards_previous_drag(self):
        for playing, view in ((False, None), (False, object()), (True, None)):
            with self.subTest(playing=playing, view_ready=view is not None):
                self.drag._context.is_playing.return_value = playing
                self.drag._context.physics_sim_view = view
                self.drag.update()
                self.assertFalse(self.drag._was_dragging)
                self.assertIsNone(self.drag._last_targets)
                self.drag._robot.initialize.assert_not_called()
                self.drag._robot.get_joint_positions.assert_not_called()

    def test_rebinds_once_after_each_stop_and_play(self):
        robot = self.drag._robot
        robot.initialize.side_effect = lambda: setattr(robot, "handles_initialized", True)
        for cycle in (1, 2):
            robot.handles_initialized = False
            self.assertTrue(self.drag._ensure_physics_ready())
            self.assertTrue(self.drag._ensure_physics_ready())
            self.assertEqual(robot.initialize.call_count, cycle)
            self.assertEqual(robot.get_dof_index.call_count, cycle * len(LAUNCHER.BASE_JOINT_NAMES))
            self.assertFalse(self.drag._was_dragging)

    def test_waits_for_handles_before_reading_joints(self):
        self.drag.update()
        self.drag._robot.initialize.assert_called_once()
        self.drag._robot.get_dof_index.assert_not_called()
        self.drag._robot.get_joint_positions.assert_not_called()


class SceneSelectionTest(unittest.TestCase):
    """Select each scene's own configuration and give useful build errors."""

    def test_each_scene_selects_its_config(self):
        for scene, config in LAUNCHER.SCENE_CONFIGS.items():
            with (
                self.subTest(scene=scene),
                patch.object(sys, "argv", [str(SCRIPT), "--scene-model", scene]),
                patch.object(LAUNCHER, "_ensure_isaac_sim_python"),
                patch.object(LAUNCHER, "_run_molmospace", return_value=0) as run,
            ):
                self.assertEqual(LAUNCHER.main(), 0)
                self.assertEqual(run.call_args.args[0].molmospace_config, config)
                self.assertEqual(LAUNCHER._load_molmospace_config(config)["scene_model"], scene)

    def test_molmospace_remains_default(self):
        with patch.object(sys, "argv", [str(SCRIPT)]):
            self.assertEqual(LAUNCHER._parse_args().scene_model, "molmospace_scene")

    def test_custom_configuration_is_preserved(self):
        with (
            patch.object(
                sys,
                "argv",
                [str(SCRIPT), "--scene-model", "rls2", "--molmospace-config", "custom.json"],
            ),
            patch.object(LAUNCHER, "_ensure_isaac_sim_python"),
            patch.object(LAUNCHER, "_run_molmospace", return_value=0) as run,
        ):
            LAUNCHER.main()
            self.assertEqual(run.call_args.args[0].molmospace_config, Path("custom.json"))

    def test_rls_resolves_to_bundled_room(self):
        config = LAUNCHER._load_molmospace_config(LAUNCHER.SCENE_CONFIGS["rls"])
        assets = LAUNCHER.WORKSPACE_ROOT / config["asset_root"]
        self.assertEqual(
            LAUNCHER._resolve_molmospace_scene_usd(config, assets),
            assets / "scenes/local/rls_studio/scene.usda",
        )

    def test_missing_rls_assets_explain_how_to_build(self):
        with tempfile.TemporaryDirectory() as directory:
            for scene in ("rls", "rls2"):
                config = LAUNCHER._load_molmospace_config(LAUNCHER.SCENE_CONFIGS[scene])
                with self.assertRaisesRegex(
                    FileNotFoundError,
                    "rls_studio" if scene == "rls" else "build_rls_scenes.sh --variant rls2",
                ):
                    LAUNCHER._resolve_molmospace_scene_usd(config, Path(directory))

    def test_unknown_scene_fails_before_isaac_startup(self):
        with (
            patch.object(sys, "argv", [str(SCRIPT), "--scene-model", "unknown"]),
            patch.object(LAUNCHER, "_ensure_isaac_sim_python") as ensure,
            contextlib.redirect_stderr(io.StringIO()),
        ):
            with self.assertRaises(SystemExit) as result:
                LAUNCHER.main()
            self.assertEqual(result.exception.code, 2)
            ensure.assert_not_called()


if __name__ == "__main__":
    unittest.main()
