"""Run the UART4 protocol against simulated hardware."""
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_k230_uart import build_harness


class WifiProtocolTest(unittest.TestCase):
    def test_wifi_uart(self):
        with tempfile.TemporaryDirectory() as tmp:
            program = build_harness(Path(tmp), "test_wifi_uart.c", ("drv_wifi.c", "drv_wifi.h"))
            subprocess.run([str(program)], cwd=tmp, check=True, timeout=10)
