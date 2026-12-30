#!/usr/bin/env python3
"""The web panel signals the saved process group only while Full Demo still runs in it."""

import signal
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "web_control"))
import control  # noqa: E402


class SavedDemoGroupTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        patch = mock.patch.object(control, "DEMO_PID_FILE", Path(folder.name) / "demo.json")
        patch.start()
        self.addCleanup(patch.stop)
        self.group = subprocess.Popen(["sleep", "30"], start_new_session=True)
        self.addCleanup(self.group.wait)
        self.addCleanup(self.group.kill)
        control.write_saved_demo_pgid(self.group.pid)

    def stop_demo(self, processes):
        panel = types.SimpleNamespace(process=None, proc_cache=[])
        with mock.patch.object(control, "scan_demo_processes", return_value=processes):
            return control.LiveControl.signal_demo_processes(panel, signal.SIGINT)

    def test_reused_number_is_left_alone(self):
        self.assertEqual(self.stop_demo([]), [])
        with self.assertRaises(subprocess.TimeoutExpired):
            self.group.wait(timeout=0.5)

    def test_running_demo_group_is_signaled(self):
        demo = {"pid": self.group.pid, "pgid": self.group.pid, "name": "full_demo.launch.py"}
        self.assertIn(f"pgid:{self.group.pid}", self.stop_demo([demo]))
        self.assertEqual(self.group.wait(timeout=5), -signal.SIGINT)


if __name__ == "__main__":
    unittest.main()
