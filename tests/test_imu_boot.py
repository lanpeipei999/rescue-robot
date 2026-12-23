"""Verify bounded boot retries and offline handling with the production IMU code."""
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_k230_uart import build_harness


class ImuBootTest(unittest.TestCase):
    def test_power_on_and_failed_probe(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = build_harness(Path(tmp), "test_imu_boot.c", ["drv_imu.c", "drv_imu.h"])
            subprocess.run([str(exe)], check=True, timeout=10)
