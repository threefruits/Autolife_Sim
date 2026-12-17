"""Scene selection must work before importing any Isaac Sim modules."""

import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/start_autolife_simulation.py"
SPEC = importlib.util.spec_from_file_location("autolife_scene_launcher", SCRIPT)
LAUNCHER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCHER)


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

    def test_missing_rls_assets_explain_how_to_build(self):
        with tempfile.TemporaryDirectory() as directory:
            for scene in ("rls", "rls2"):
                config = LAUNCHER._load_molmospace_config(LAUNCHER.SCENE_CONFIGS[scene])
                with self.assertRaisesRegex(
                    FileNotFoundError, f"build_rls_scenes.sh --variant {scene}"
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
