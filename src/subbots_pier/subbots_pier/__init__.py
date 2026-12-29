"""Pier marker recognition for a single BGR camera or a recorded video."""

from .api import Detection, FrameResult, PierDetector, render

__version__ = "3.1.0"
__all__ = ["Detection", "FrameResult", "PierDetector", "render"]
