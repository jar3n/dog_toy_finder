"""Host tests for the Pico IR failsafe state machine.

The firmware runs on a Pico, but the failsafe decision logic is kept free of
SDK/micro-ROS headers so it can be compiled and exercised with the host GCC:

    PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s firmware/tests

Each run compiles the C test into a temporary directory, so no build artifacts
are left in the repository.
"""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TESTS_DIR.parents[1]
FIRMWARE_DIR = REPO_ROOT / "firmware" / "pico_microros"


@unittest.skipUnless(shutil.which("gcc"), "gcc is not available")
class IrReflexStateMachineTests(unittest.TestCase):
    """Compile and run the hardware-independent reflex tests."""

    def test_ir_reflex_state_machine(self):
        with tempfile.TemporaryDirectory(prefix="dtf-ir-reflex-") as tmp:
            binary = Path(tmp) / "test_ir_reflex"
            command = [
                "gcc",
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(FIRMWARE_DIR),
                str(TESTS_DIR / "test_ir_reflex.c"),
                str(FIRMWARE_DIR / "motor" / "ir_reflex.c"),
                "-lm",
                "-o",
                str(binary),
            ]
            subprocess.run(command, check=True)
            completed = subprocess.run(
                [str(binary)], check=False, capture_output=True, text=True
            )
            self.assertEqual(
                completed.returncode,
                0,
                "stdout=%s\nstderr=%s"
                % (completed.stdout, completed.stderr),
            )
            self.assertIn("all host tests passed", completed.stdout)


if __name__ == "__main__":
    unittest.main()
