"""Closed-guard return steering using the native mission code."""
import unittest

import test_hold_guard


class NativeReturnTest(unittest.TestCase):
    def test_bounded_pivot_and_visual_handoff(self):
        test_hold_guard.GuardTest().run_guard(
            "-I.", "-DBAY_LAUNCH_X_MM=-150", "-DBAY_LAUNCH_Y_MM=-800",
            "-DZONE_FIRST_RPM=30", source="../../tests/test_native_return.c")
