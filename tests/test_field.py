import sys
import unittest
from contextlib import ExitStack, redirect_stderr
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from lidar_feedback import field


class FieldCommandTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        directory = stack.enter_context(TemporaryDirectory())
        self.checkout = Path(directory)
        (self.checkout / "lidarmove.py").touch()
        stack.enter_context(patch.object(field, "LIDARMEASURE", self.checkout))
        stack.enter_context(patch.object(sys, "path", sys.path.copy()))
        self.launcher = stack.enter_context(patch.object(field.subprocess, "Popen"))
        self.process = self.launcher.return_value.__enter__.return_value
        self.process.wait.return_value = 0
        self.preview = stack.enter_context(patch.object(field, "_dry_run", return_value=0))
        self.damp = stack.enter_context(patch.object(field, "_damp_run", return_value=0))

    def test_dry_run_uses_preview_without_starting_acquisition(self):
        args = ["--wind-scan", "examples/downwind-range.json", "--dry-run"]
        self.assertEqual(field.main(args), 0)
        self.preview.assert_called_once_with(args)
        self.launcher.assert_not_called()
        self.damp.assert_not_called()

    def test_damp_run_routes_to_mount_only_with_field_options(self):
        args = ["--wind-scan", "examples/downwind-range.json", "--path", "timing.csv"]
        self.assertEqual(field.main([*args, "--damp-run"]), 0)
        self.damp.assert_called_once_with(args)
        self.launcher.assert_not_called()
        self.preview.assert_not_called()

    def test_damp_and_dry_run_are_mutually_exclusive(self):
        with redirect_stderr(StringIO()) as errors:
            self.assertEqual(field.main(["--damp-run", "--dry-run"]), 2)
        self.assertIn("either --dry-run or --damp-run", errors.getvalue())
        self.damp.assert_not_called()
        self.preview.assert_not_called()
        self.launcher.assert_not_called()

    def test_live_run_forwards_paths_and_options_to_acquisition(self):
        self.assertEqual(field.main(["--path=wind.csv", "--wind-scan", "site.json", "--speed-limit", "1"]), 0)
        self.launcher.assert_called_once_with([
            str(self.checkout / "run-python"), "lidarmove.py", "--stop-at-end", "--save-scan-replay",
            "--forward-fixed-scan",
            f"--path={Path('wind.csv').resolve()}", "--wind-scan", str(Path("site.json").resolve()),
            "--speed-limit", "1",
        ])
        self.preview.assert_not_called()
        self.damp.assert_not_called()

    def test_live_run_waits_for_acquisition_to_save_after_ctrl_c(self):
        self.process.wait.side_effect = [KeyboardInterrupt, 0]
        self.assertEqual(field.main([]), 0)
        self.assertEqual(self.process.wait.call_count, 2)
