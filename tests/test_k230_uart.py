"""Compile the production UART driver with a fake USART3 and run its protocol tests."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest


HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent / "embedded" / "stm32"


def build_harness(work, source, extra=(), defines=()):
    compiler = os.environ.get("CC") or shutil.which("gcc") or (
        r"C:\Program Files (x86)\Dev-Cpp\MinGW64\bin\gcc.exe"
    )
    for name in ("drv_k230.c", "drv_k230.h", "bsp_core.h", "board_pins.h", "car_config.h", *extra):
        shutil.copyfile(FIRMWARE / name, work / name)
    for name in ("mock_uart.h", source):
        shutil.copyfile(HERE / name, work / name)
    program = work / "test_uart.exe"
    subprocess.run(
        [compiler, "-std=c99", "-Wall", "-Wextra", "-Werror", *("-D" + item for item in defines), source, "-o", program.name],
        cwd=work, check=True, timeout=30,
    )
    return program


class K230ProtocolTest(unittest.TestCase):
    def test_deep_bench_protocol(self):
        with tempfile.TemporaryDirectory() as temporary_dir:
            work = Path(temporary_dir)
            program = build_harness(work, "test_k230_uart.c", defines=("SHOPB_DEEP_BENCH",))
            subprocess.run([str(program)], cwd=work, check=True, timeout=10)

    def test_uart_driver(self):
        with tempfile.TemporaryDirectory() as temporary_dir:
            work = Path(temporary_dir)
            program = build_harness(work, "test_k230_uart.c")
            subprocess.run([str(program)], cwd=work, check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
