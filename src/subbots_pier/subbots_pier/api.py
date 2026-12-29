"""Stable, camera-independent interface over the original v3 implementation."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
import time
from typing import Optional, Tuple

import cv2 as cv
import numpy as np

from . import pier_grid_v3 as core

Point = Tuple[float, float]


@dataclass(frozen=True)
class Detection:
    """A confirmed marker in original image pixels. The grid may be unknown."""

    label: str
    cell: Optional[str]
    bbox_xyxy: Tuple[int, int, int, int]
    center_xy: Point
    quad_xy: Tuple[Point, ...]
    evidence: str
    cell_source: str


@dataclass(frozen=True)
class FrameResult:
    """Per-frame snapshot. No mutable OpenCV buffers are exposed."""

    sequence: int
    timestamp_s: float
    width: int
    height: int
    detections: Tuple[Detection, ...]
    schema_version: int = 1

    def to_dict(self):
        """Return a plain JSON-compatible object, including empty frames."""
        return json.loads(self.to_json())

    def to_json(self) -> str:
        return json.dumps(asdict(self), allow_nan=False, separators=(",", ":"))


def _check_frame(frame):
    if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8:
        raise TypeError("Expected a NumPy uint8 BGR frame.")
    if frame.ndim != 3 or frame.shape[2] != 3 or min(frame.shape[:2]) < 2:
        raise ValueError("Expected a non-empty H x W x 3 BGR frame.")
    return np.ascontiguousarray(frame)


def _detection(name, cell, q, hits, width, height):
    # Direct observations return the original quadrilateral. Only the patch
    # tracker emits a translated one when a fresh contour was unavailable.
    direct = next((h for h in hits if h[0] == name and np.array_equal(q, h[3])), None)
    evidence = "contour" if direct is not None else "patch"
    source = (
        "unknown"
        if not cell
        else ("observed" if direct is not None and direct[-1] == cell else "retained")
    )
    x, y, w, h = cv.boundingRect(q)
    box = (max(0, x), max(0, y), min(width, x + w), min(height, y + h))
    center = tuple(float(x) for x in q.mean(axis=0))
    corners = tuple((float(x), float(y)) for x, y in q)
    return Detection(name, cell, box, center, corners, evidence, source)


class PierDetector:
    """Own one instance per stream. Call process once per new frame, in order."""

    def __init__(self):
        self.reset()

    def reset(self):
        """Forget all tracks and restart sequence numbering for a new run."""
        self._live = core.LiveDisplay()
        self._last = None
        self._shape = None
        self._sequence = 0

    def process(self, frame: np.ndarray, timestamp_s: Optional[float] = None) -> FrameResult:
        """Process an unannotated BGR8 frame. Timestamps are in seconds.

        With no timestamp, use a monotonic clock. Supply capture times for
        replay. For seeks, camera swaps or clock changes call reset() first.
        """
        frame = _check_frame(frame)
        now = time.monotonic() if timestamp_s is None else float(timestamp_s)
        if not math.isfinite(now) or now < 0:
            raise ValueError("timestamp_s must be finite and nonnegative.")
        if self._last is not None and now <= self._last:
            raise ValueError(
                "Use strictly increasing timestamps or call reset() for a new stream."
            )
        h, w = frame.shape[:2]
        if self._shape != (h, w) or (self._last is not None and now - self._last > 0.25):
            self._live = core.LiveDisplay()
        hits = core.detect(frame)
        visible = self._live.update(frame, now, hits)
        detections = tuple(
            _detection(name, cell, q, hits, w, h)
            for name, cell, q in sorted(visible, key=lambda v: float(v[2][:, 0].mean()))
        )
        result = FrameResult(self._sequence, now, w, h, detections)
        self._last = now
        self._shape = (h, w)
        self._sequence += 1
        return result


def render(frame: np.ndarray, result: FrameResult, *, panel: bool = False) -> np.ndarray:
    """Copy a frame and draw labels. panel=True adds a resized operator readout."""
    frame = _check_frame(frame)
    if frame.shape[:2] != (result.height, result.width):
        raise ValueError("Frame dimensions do not match this result.")
    visible = [(d.label, d.cell, np.asarray(d.quad_xy, np.float32)) for d in result.detections]
    return core.screen(frame, visible) if panel else core.overlay(frame, visible)
