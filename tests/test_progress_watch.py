import sys
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'simulation/controller'))
try:
    from progress_watch import ProgressWatch
finally:
    sys.path.pop(0)


class ProgressTest(unittest.TestCase):
    def test_full_window_only(self):
        watch=ProgressWatch()
        for tick in range(150):
            self.assertFalse(watch.stalled(tick,0,0,0,0))
        self.assertTrue(watch.stalled(150,0,0,0,0))

    def test_round_trip_is_motion(self):
        for motion in ((9,12,0,0),(0,0,3,0),(0,0,0,10)):
            watch=ProgressWatch()
            for tick in range(151):
                self.assertFalse(watch.stalled(tick,*(motion if tick==75 else (0,0,0,0))))
