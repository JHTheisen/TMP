"""Physical limits and cross-language admission agreement, without hardware."""
import math
from pathlib import Path
import random
import shutil
import subprocess
import tempfile
import unittest

from keyframe_planner import MotionCapabilities, axis_feasible, minimum_seconds, segment_duration


CAPS = MotionCapabilities((2000, 2400, 2000), (2000, 2400, 2000), 1000, 60000)


class PlannerTests(unittest.TestCase):
    def test_recorded_yaw_and_other_limiting_axes(self):
        self.assertEqual(math.ceil(1000 * minimum_seconds(1065, 2000, 2000)), 1460)
        self.assertFalse(axis_feasible(-1065, 1250, 2000, 2000))
        for deltas, limiting in (((-1065, 60, -625), 0), ((20, -5000, 30), 1), ((20, 30, 9000), 2)):
            duration = segment_duration(deltas, 1250, CAPS)
            times = [minimum_seconds(d, s, a) for d, s, a in zip(deltas, CAPS.speeds, CAPS.accelerations)]
            self.assertEqual(times.index(max(times)), limiting)
            self.assertGreaterEqual(duration, math.ceil(max(times) * 1000))
            for d, s, a in zip(deltas, CAPS.speeds, CAPS.accelerations):
                self.assertTrue(axis_feasible(d, duration, s, a))
        self.assertEqual(segment_duration((-1065, 60, -625), 1250, CAPS), 1468)

    def test_feasible_requested_duration_is_preserved(self):
        self.assertEqual(segment_duration((1000, -500, 0), 10000, CAPS), 10000)
        self.assertEqual(segment_duration((0, 0, 0), 1250, CAPS), 1250)

    def test_signs_tiny_zero_overflow_and_sparse_profile(self):
        for sign in (-1, 1):
            for distance in (4, 5, 10, 1065):
                duration = segment_duration((sign * distance, 0, 0), 1000, CAPS)
                self.assertTrue(axis_feasible(sign * distance, duration, 2000, 2000))
        self.assertEqual(segment_duration((0, 0, 0), 1, CAPS), 1000)
        for delta, requested in (((1, 0, 0), 1000), ((10, 0, 0), 20000),
                                 ((200000, 0, 0), 1000), ((2147483648, 0, 0), 1250)):
            with self.assertRaises(ValueError):
                segment_duration(delta, requested, CAPS)

    def test_actual_cpp_planner_agrees_at_boundaries_and_random_profiles(self):
        compiler = shutil.which("g++") or "C:/Strawberry/c/bin/g++.exe"
        if not Path(compiler).is_file():
            self.skipTest("C++ compiler unavailable for firmware planner agreement test")
        root = Path(__file__).resolve().parents[1]
        cases = [(d, ms, speed, accel)
                 for d in (0, 1, -1, 4, -10, 19, 20, -1065, 5000, 9000, 2147483647, -2147483648)
                 for ms in (999, 1000, 1250, 1459, 1460, 1468, 5000, 20000, 60000, 60001)
                 for speed, accel in ((2000, 2000), (2400, 2400), (80, 250))]
        randomizer = random.Random(42)
        cases += [(randomizer.randint(-100000, 100000), randomizer.randint(1000, 60000),
                   randomizer.randint(1, 3000), randomizer.randint(1, 3000)) for _ in range(3000)]
        with tempfile.TemporaryDirectory() as directory:
            executable = str(Path(directory) / "planner.exe")
            subprocess.run([compiler, "-std=c++11", str(root / "tests/keyframe_planner_oracle.cpp"), "-o", executable], check=True, capture_output=True)
            result = subprocess.run([executable], input="".join("%d %d %d %d\n" % case for case in cases),
                                    text=True, capture_output=True, check=True)
        actual = result.stdout.splitlines()
        self.assertEqual(len(actual), len(cases))
        for case, accepted in zip(cases, actual):
            self.assertEqual(axis_feasible(*case), accepted == "1", case)


if __name__ == "__main__":
    unittest.main()
