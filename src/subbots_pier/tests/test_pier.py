import contextlib
import io
import json
import unittest
from unittest.mock import patch

import cv2 as cv
import numpy as np

from subbots_pier import PierDetector, render
from subbots_pier import pier_grid_v3 as core
from subbots_pier.cli import main


class TestVision(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv.setNumThreads(2)
        cls.wall, cls.truth = core.demo(None)
        cls.left = cls.wall[:, 50:850]
        cls.right = cls.wall[:, 410:1210]

    def test_visible_headers_define_column(self):
        for frame, names in [
            (self.left, {"Dent": "B1", "Rust": "D2", "Marine Growth": "C2"}),
            (self.right, {"Marine Growth": "C2", "Rust": "D2", "Missing Bolt": "E1"}),
        ]:
            got = {n: c for n, _, _, _, c in core.detect(frame)}
            self.assertEqual(got, names)

    def test_row_relative_to_wall(self):
        for top, bottom in ((0, 530), (450, 0)):
            shifted = cv.copyMakeBorder(
                self.left, top, bottom, 0, 0, cv.BORDER_CONSTANT, value=(120, 90, 20)
            )
            got = {n: c for n, _, _, _, c in core.detect(shifted)}
            self.assertEqual(got, {"Dent": "B1", "Marine Growth": "C2", "Rust": "D2"})

    def test_different_placements_and_rotations(self):
        for seed in (1, 3, 12, 19):
            img, truth = core.demo(seed)
            self.assertEqual({n: c for n, _, _, _, c in core.detect(img)}, truth)

    def test_confirmed_results_and_coordinates(self):
        det = PierDetector()
        source = self.left.copy()
        for k in range(8):
            result = det.process(self.left, k / 15)
            if k < 6:
                self.assertFalse(result.detections)
        self.assertEqual(result.sequence, 7)
        self.assertEqual(len(result.detections), 3)
        self.assertEqual({d.cell for d in result.detections}, {"B1", "C2", "D2"})
        for d in result.detections:
            x0, y0, x1, y1 = d.bbox_xyxy
            cx, cy = d.center_xy
            self.assertTrue(0 <= x0 < cx < x1 <= result.width)
            self.assertTrue(0 <= y0 < cy < y1 <= result.height)
            self.assertEqual(len(d.quad_xy), 4)
            self.assertEqual((d.evidence, d.cell_source), ("contour", "observed"))
        self.assertEqual(json.loads(result.to_json()), result.to_dict())
        drawn = render(self.left, result)
        self.assertEqual(drawn.shape, source.shape)
        self.assertTrue(np.any(drawn != source))
        self.assertGreater(render(self.left, result, panel=True).shape[0], source.shape[0])
        np.testing.assert_array_equal(source, self.left)

    def test_unlocated_and_empty_frames(self):
        crop = self.wall[135:258, 292:422].copy()
        det = PierDetector()
        for k in range(8):
            result = det.process(crop, k / 15)
        self.assertEqual(
            [(d.label, d.cell, d.cell_source) for d in result.detections],
            [("Dent", None, "unknown")],
        )
        self.assertEqual(det.process(np.zeros_like(crop), 8 / 15).detections, ())

    def test_patch_recovery_and_expiry(self):
        det = PierDetector()
        direct = core.detect(self.left)
        with patch.object(core, "detect", return_value=direct):
            for k in range(8):
                det.process(self.left, k / 15)
        with patch.object(core, "detect", return_value=[]):
            result = det.process(self.left, 8 / 15)
            self.assertEqual(len(result.detections), 3)
            self.assertTrue(
                all(
                    (d.evidence, d.cell_source) == ("patch", "retained")
                    for d in result.detections
                )
            )
            self.assertFalse(det.process(self.left, 0.71).detections)

    def test_location_expires_on_lost_headers(self):
        det = PierDetector()
        hits = core.detect(self.left)
        with patch.object(core, "detect", return_value=hits):
            for k in range(8):
                det.process(self.left, k / 15)
        with patch.object(core, "detect", return_value=[(*h[:4], None) for h in hits]):
            result = det.process(self.left, 8 / 15)
            self.assertEqual({d.cell_source for d in result.detections}, {"retained"})
            for k in range(9, 19):
                result = det.process(self.left, k / 15)
            self.assertEqual({d.cell_source for d in result.detections}, {"unknown"})

    def test_gap_resolution_reset_and_bad_clock(self):
        det = PierDetector()
        hits = core.detect(self.left)
        with patch.object(core, "detect", return_value=hits):
            for k in range(8):
                det.process(self.left, k / 15)
            self.assertFalse(det.process(self.left, 1.0).detections)
            for k in range(1, 9):
                det.process(self.left, 1 + k / 15)
            self.assertFalse(det.process(self.left[:-1], 1.6).detections)
            for ts in (1.6, 1.5, -1, float("nan"), float("inf")):
                with self.assertRaises(ValueError):
                    det.process(self.left, ts)
            det.reset()
            self.assertEqual(det.process(self.left, 0.0).sequence, 0)

    def test_bad_frame_and_wrong_overlay_dimensions(self):
        det = PierDetector()
        for arr in [
            None,
            np.zeros((9, 10, 3), np.float32),
            np.zeros((9, 10), np.uint8),
            np.zeros((0, 55, 3), np.uint8),
        ]:
            with self.assertRaises((ValueError, TypeError)):
                det.process(arr, 0.0)
        with self.assertRaises(ValueError):
            render(self.wall, det.process(self.left, 0.0))

    def test_jsonl_cli_has_no_status_text(self):
        stdout, stderr = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
            code = main(["--demo", "--headless", "--jsonl", "-", "--max-frames", "8"])
        self.assertEqual(code, 0)
        records = [json.loads(s) for s in stdout.getvalue().splitlines()]
        self.assertEqual([x["sequence"] for x in records], list(range(8)))
        self.assertEqual(len(records[-1]["detections"]), 3)

    def test_no_markers(self):
        self.assertEqual(core.detect(np.full((360, 640, 3), 138, np.uint8)), [])


if __name__ == "__main__":
    unittest.main()
