"""Numerical regression tests for latency sign and rejection behavior."""
import unittest
from pathlib import Path
import tempfile
from types import SimpleNamespace
import cv2
import numpy as np
from align_latency import cumulative_gyro, estimate_lag, fit_rotation, interval_gyro, resolve_intrinsics, remove_startup_bias


class AlignmentTests(unittest.TestCase):
    def test_initial_hold_removes_device_bias_and_rejects_movement(self):
        times = np.arange(0., 4., .002)
        truth = np.zeros((len(times), 3))
        truth[times > 2, 1] = .08
        biased = truth + [.012, -.033, .007]
        corrected, bias = remove_startup_bias(times, biased)
        np.testing.assert_allclose(corrected, truth, atol=1e-12)
        moving = biased.copy()
        moving[times < 1, 0] += .2 * np.sin(times[times < 1] * 20)
        with self.assertRaises(ValueError):
            remove_startup_bias(times, moving)

    def test_calibration_scale_and_explicit_override(self):
        with tempfile.TemporaryDirectory() as temporary:
            config = Path(temporary) / "camera.cfg"
            config.write_text("calibration_width=640\ncalibration_height=480\nfx=148\nfy=152\ncx=300\ncy=240\nk1=0.1\n", encoding="utf-8")
            args = SimpleNamespace(config=str(config), fx=None, fy=40., cx=0., cy=None, fov=210.)
            report = resolve_intrinsics(args, 160, 120)
            self.assertEqual((args.fx, args.fy, args.cx, args.cy), (37., 40., 0., 60.))
            self.assertTrue(report["nonzero_distortion_ignored"])
            self.assertEqual(report["recorded_width"], 160)

    def setUp(self):
        self.times = np.arange(0., 20., .002)
        self.gyro = np.zeros((len(self.times), 3))
        for center, amplitude in zip([2.1, 3.4, 5.7, 7., 9.8, 11.1, 13.7, 16.2, 18.],
                                     [.9, -.65, 1.2, -.8, 1., -.6, .8, -1., .65]):
            self.gyro[:, 1] += amplitude * np.exp(-((self.times - center) / .15) ** 2)
        frames = np.arange(.5, 19.5, 1 / 30)
        self.intervals = np.column_stack([frames[:-1], frames[1:]])

    def test_receipt_delay_has_positive_sign(self):
        integrated = cumulative_gyro(self.times, self.gyro)
        visual = interval_gyro(self.intervals, self.times, integrated, .083)
        report, _ = estimate_lag(self.intervals, visual, self.times, self.gyro)
        self.assertTrue(report["accepted"], report)
        self.assertAlmostEqual(report["camera_latency_ms"], 83., places=4)
        self.assertGreaterEqual(report["estimated_uncertainty_ms"], 16.)

    def test_stationary_recording_is_rejected(self):
        report, _ = estimate_lag(self.intervals, np.zeros((len(self.intervals), 3)), self.times, self.gyro * 0)
        self.assertFalse(report["accepted"])

    def test_static_tracking_density_does_not_define_time_halves(self):
        gyro = np.zeros_like(self.gyro)
        for center, amplitude in zip([6.4, 7.2, 8.1, 9.3, 11.1, 12.3, 13.6, 15.2, 16.6, 18.],
                                     [.9, -.7, 1.2, -.8, 1., -.6, .9, -1.1, .8, -.7]):
            gyro[:, 1] += amplitude * np.exp(-((self.times - center) / .15) ** 2)
        middle = self.intervals.mean(axis=1)
        # Static frames all track; only one in three moving pairs survives.
        keep = (middle < 6) | (np.arange(len(middle)) % 3 == 0)
        intervals = self.intervals[keep]
        visual = interval_gyro(intervals, self.times, cumulative_gyro(self.times, gyro), .217)
        report, _ = estimate_lag(intervals, visual, self.times, gyro)
        self.assertTrue(report["accepted"], report)
        self.assertEqual(report["split_basis"], "elapsed_time_midpoint")
        self.assertEqual(report["split_lags_ms"], [217., 217.])

    def test_motion_only_in_later_time_half_is_still_rejected(self):
        gyro = self.gyro.copy()
        gyro[self.times < 11] = 0
        visual = interval_gyro(self.intervals, self.times, cumulative_gyro(self.times, gyro), .083)
        report, _ = estimate_lag(self.intervals, visual, self.times, gyro)
        self.assertFalse(report["accepted"])
        self.assertIsNone(report["split_lags_ms"][0])

    def test_inconsistent_time_half_delays_are_rejected(self):
        integrated = cumulative_gyro(self.times, self.gyro)
        visual = interval_gyro(self.intervals, self.times, integrated, .083)
        later = self.intervals.mean(axis=1) >= 10
        visual[later] = interval_gyro(self.intervals[later], self.times, integrated, .220)
        report, _ = estimate_lag(self.intervals, visual, self.times, self.gyro)
        self.assertFalse(report["accepted"])

    def test_periodic_ambiguous_motion_is_rejected(self):
        gyro = self.gyro.copy()
        gyro[:, 1] = np.sin(self.times * 2 * np.pi / .2)
        visual = interval_gyro(self.intervals, self.times, cumulative_gyro(self.times, gyro), .083)
        report, _ = estimate_lag(self.intervals, visual, self.times, gyro)
        self.assertFalse(report["accepted"])

    def test_bearing_rotation_camera_sign_and_outlier_rejection(self):
        rng = np.random.default_rng(7)
        before = rng.normal(size=(100, 3))
        before[:, 2] += 3
        before /= np.linalg.norm(before, axis=1, keepdims=True)
        expected = np.array([.008, -.02, .015])
        rotation = cv2.Rodrigues(-expected)[0]
        after = before @ rotation.T
        after[:8] = rng.normal(size=(8, 3))
        after[:8] /= np.linalg.norm(after[:8], axis=1, keepdims=True)
        estimated, count = fit_rotation(before, after)
        np.testing.assert_allclose(estimated, expected, atol=1e-6)
        self.assertGreaterEqual(count, 90)


if __name__ == "__main__":
    unittest.main()
