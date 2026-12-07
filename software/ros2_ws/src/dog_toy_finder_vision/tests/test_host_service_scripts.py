"""Tests for the combined host-service stop script.

The stop script must only kill the processes recorded in its PID files, tolerate
a stale PID file, and refuse to kill an unrelated process that happens to reuse
a PID. It must also keep going when one service cannot be stopped.
"""

import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[5]
SCRIPTS = REPO_ROOT / "scripts"


def _spawn_fake_service(marker):
    """Return a sleeping process whose cmdline contains ``marker``."""
    command = [sys.executable, "-c", "import time; time.sleep(30)", marker]
    process = subprocess.Popen(command, stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
    # Give the interpreter time to reach sleep so /proc/<pid>/cmdline is set.
    time.sleep(0.2)
    return process


class StopScriptTests(unittest.TestCase):
    def _run_stop(self, yolo_pid_file, stereo_pid_file):
        environment = dict(os.environ)
        environment["DTF_YOLO_PID_FILE"] = str(yolo_pid_file)
        environment["DTF_STEREO_PID_FILE"] = str(stereo_pid_file)
        return subprocess.run(
            [str(SCRIPTS / "stop_host_vision_services.sh")],
            env=environment, text=True, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, check=False)

    def _start_fake(self, marker):
        process = _spawn_fake_service(marker)
        self.addCleanup(self._reap, process)
        return process

    @staticmethod
    def _reap(process):
        if process.poll() is None:
            process.kill()
            process.wait()

    def test_stops_both_recorded_services(self):
        with tempfile.TemporaryDirectory() as directory:
            yolo_pid_file = Path(directory) / "yolo.pid"
            stereo_pid_file = Path(directory) / "stereo.pid"
            yolo = self._start_fake("yolo_service.py")
            stereo = self._start_fake("stereo_service.py")
            yolo_pid_file.write_text(str(yolo.pid))
            stereo_pid_file.write_text(str(stereo.pid))

            result = self._run_stop(yolo_pid_file, stereo_pid_file)

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertFalse(yolo_pid_file.exists())
            self.assertFalse(stereo_pid_file.exists())
            self.assertIsNotNone(yolo.poll(), "detector was not stopped")
            self.assertIsNotNone(stereo.poll(), "depth service was not stopped")
            self.assertIn("detector service stopped", result.stdout)
            self.assertIn("stereo depth service stopped", result.stdout)

    def test_stale_pid_file_is_removed_without_error(self):
        with tempfile.TemporaryDirectory() as directory:
            yolo_pid_file = Path(directory) / "yolo.pid"
            stereo_pid_file = Path(directory) / "stereo.pid"
            yolo_pid_file.write_text("999999")

            result = self._run_stop(yolo_pid_file, stereo_pid_file)

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("not running", result.stdout)
            self.assertFalse(yolo_pid_file.exists())

    def test_unrelated_process_is_not_killed(self):
        process = self._start_fake("some_other_program.py")
        with tempfile.TemporaryDirectory() as directory:
            yolo_pid_file = Path(directory) / "yolo.pid"
            stereo_pid_file = Path(directory) / "stereo.pid"
            yolo_pid_file.write_text(str(process.pid))

            result = self._run_stop(yolo_pid_file, stereo_pid_file)

            self.assertNotEqual(result.returncode, 0)
            self.assertIn("refusing to stop", result.stderr)
            self.assertIsNone(process.poll(), "unrelated process was killed")
            self.assertTrue(yolo_pid_file.exists())

    def test_other_service_is_stopped_when_one_refuses(self):
        unrelated = self._start_fake("some_other_program.py")
        stereo = self._start_fake("stereo_service.py")
        with tempfile.TemporaryDirectory() as directory:
            yolo_pid_file = Path(directory) / "yolo.pid"
            stereo_pid_file = Path(directory) / "stereo.pid"
            yolo_pid_file.write_text(str(unrelated.pid))
            stereo_pid_file.write_text(str(stereo.pid))

            result = self._run_stop(yolo_pid_file, stereo_pid_file)

            self.assertNotEqual(result.returncode, 0)
            self.assertIn("refusing to stop", result.stderr)
            self.assertIsNone(unrelated.poll(), "unrelated process was killed")
            self.assertIsNotNone(stereo.poll(), "depth service was not stopped")
            self.assertFalse(stereo_pid_file.exists())


if __name__ == "__main__":
    unittest.main()
