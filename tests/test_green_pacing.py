"""Verify byte spacing of both K230 packet types across a timer wrap."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "embedded" / "k230"))
try:
    import k230_green_mission as mission
finally:
    sys.path.pop(0)


class UartTimingTest(unittest.TestCase):
    def test_payload_and_gap(self):
        packets = (mission.preview_frame(10, None, 0),
                   mission.mission_frame(12345, 11, (1, -10, 75, 7000, 3, 0)))
        now = 4050
        writes = []

        def clock():
            nonlocal now
            now += 20
            return now % 4096

        with patch.object(mission, "time") as timer:
            timer.ticks_us = clock
            timer.ticks_diff = lambda a, b: (a - b + 2048) % 4096 - 2048
            send = mission.paced_sender(lambda ch: writes.append((ch, now)))
            for packet in packets:
                send(packet)

        self.assertEqual([ch for ch, _ in writes], list("".join(packets)))
        for (_, earlier), (_, later) in zip(writes, writes[1:]):
            self.assertGreaterEqual(later - earlier, mission.UART_GAP_US)
        self.assertLess(now - 4050, mission.SEND_MS * 1000)
