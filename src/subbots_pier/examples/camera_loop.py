"""Minimal drop-in example. The calling application owns all camera and GUI I/O."""

import cv2
import time
from subbots_pier import PierDetector, render


def main():
    camera = cv2.VideoCapture(0)
    detector = PierDetector()
    try:
        while True:
            ok, bgr = camera.read()
            if not ok:
                raise SystemExit("No new frame from camera 0.")
            result = detector.process(bgr, time.monotonic())
            # Replace the print with the stack's telemetry publisher.
            print(result.to_json(), flush=True)
            cv2.imshow("Inspection", render(bgr, result, panel=True))
            if cv2.waitKey(1) & 255 in (ord("q"), 27):
                break
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
