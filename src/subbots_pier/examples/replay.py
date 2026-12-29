"""Run headlessly at video timestamps and list the first occurrence of each confirmed label and cell."""

import sys
from pathlib import Path
import cv2
from subbots_pier import PierDetector


def inspect(path):
    detector = PierDetector()
    camera = cv2.VideoCapture(str(path))
    try:
        fps = camera.get(cv2.CAP_PROP_FPS)
        if not 0 < fps <= 240:
            raise SystemExit("Cannot open video or source FPS unavailable.")
        count = 0
        first = {}
        while True:
            ok, bgr = camera.read()
            if not ok:
                break
            result = detector.process(bgr, timestamp_s=count / fps)
            for d in result.detections:
                first.setdefault((d.label, d.cell), result.timestamp_s)
            count += 1
        if not count:
            raise SystemExit("No frames decoded.")
        for (label, cell), stamp in first.items():
            print(f"{stamp:6.2f}s   {label:<14} {cell or 'grid unavailable'}")
        print(f"Decoded {count} frames.")
    finally:
        camera.release()


if __name__ == "__main__":
    inspect(
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(__file__).resolve().parents[1] / "assets" / "underwater_test.mp4"
    )
