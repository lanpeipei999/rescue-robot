"""Run the real mission state machine with simulated time, IMU and camera."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_k230_uart import FIRMWARE


class GuardTest(unittest.TestCase):
    def run_guard(self, *flags, source="tests/guard.c"):
        compiler = os.environ.get("CC") or shutil.which("gcc") or (
            r"C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe"
        )
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "guard.exe"
            subprocess.run(
                [compiler, "-std=c99", "-Wall", "-Wextra", "-Werror", *flags,
                 source, "-o", str(exe)],
                cwd=FIRMWARE, check=True, timeout=30,
            )
            subprocess.run([str(exe)], check=True, timeout=10)

    def test_hold_recovery_with_tilt_off_by_default(self):
        self.run_guard("-DEXPECT_GUARD_OFF")

    def test_experimental_tilt_on_host_only(self):
        self.run_guard("-DENABLE_TILT_GUARD=1")

    def test_two_wheel_controller(self):
        self.run_guard(source="tests/drive.c")
