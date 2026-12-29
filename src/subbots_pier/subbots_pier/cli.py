"""Camera, video and deterministic demo entry point."""

import argparse
from contextlib import ExitStack, closing, redirect_stdout
import sys
import time
import cv2 as cv

from . import __version__, PierDetector, render
from . import demo, pier_grid_v3 as core


def parse_args(argv):
    p = argparse.ArgumentParser(description="Subbots pier markers and A1–F2 grid locations.")
    p.add_argument("--version", action="version", version=__version__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument(
        "--demo", action="store_true", help="Run the eight-second synthetic sweep."
    )
    mode.add_argument(
        "--source", default="0", help="Camera index (default 0), file or OpenCV-compatible URL."
    )
    p.add_argument("--headless", action="store_true", help="No window or keyboard needed.")
    p.add_argument(
        "--jsonl",
        metavar="PATH",
        help="New JSON Lines file, or - for stdout. Includes empty frames.",
    )
    p.add_argument("--max-frames", type=int, help="Stop after N frames.")
    p.add_argument(
        "--no-panel",
        action="store_true",
        help="Keep the native image dimensions in the viewer.",
    )
    args = p.parse_args(argv)
    if args.max_frames is not None and args.max_frames < 1:
        p.error("--max-frames must be positive")
    return args


def run(args):
    cv.setNumThreads(2)
    detector = PierDetector()
    window = "Subbots | Pier grid"
    expected = set(core.demo(None)[1].items()) if args.demo else set()
    seen = set()
    previous = None
    count = 0
    with ExitStack() as stack:
        stream = None
        if args.jsonl:
            stream = (
                sys.stdout
                if args.jsonl == "-"
                else stack.enter_context(open(args.jsonl, "x", encoding="utf-8"))
            )
        if args.jsonl == "-":
            # Keep any status text from the legacy stream reader out of JSON.
            stack.enter_context(redirect_stdout(sys.stderr))
        frames = demo.sweep() if args.demo else core.capture_frames(args.source)
        stack.enter_context(closing(frames))
        start = time.monotonic()
        for frame, now, live in frames:
            result = detector.process(frame, now)
            count += 1
            if stream is not None:
                print(result.to_json(), file=stream, flush=True)
            summary = tuple(sorted((d.label, d.cell or "--") for d in result.detections))
            if summary != previous:
                print(
                    f"{now:7.2f}s  " + (" | ".join(f"{n}  {c}" for n, c in summary) or "-"),
                    file=sys.stderr,
                )
                previous = summary
            if args.demo:
                seen.update((d.label, d.cell) for d in result.detections if d.cell)
            if not args.headless:
                image = render(frame, result, panel=not args.no_panel)
                if count == 1:
                    try:
                        cv.namedWindow(window, cv.WINDOW_NORMAL)
                    except cv.error as exc:
                        raise RuntimeError(
                            "No OpenCV window available. Use --headless or a GUI-enabled OpenCV build."
                        ) from exc
                    stack.callback(cv.destroyAllWindows)
                    h, w = image.shape[:2]
                    scale = min(1400 / w, 830 / h, 1.0)
                    cv.resizeWindow(window, round(w * scale), round(h * scale))
                cv.imshow(window, image)
                ms = 1 if live else max(1, round(1000 * (start + now - time.monotonic())))
                if cv.waitKey(ms) & 255 in (ord("q"), ord("Q"), 27):
                    break
            if args.max_frames and count >= args.max_frames:
                break
        else:
            if count and live:
                raise RuntimeError("Live camera disconnected or timed out.")
        if not count:
            raise RuntimeError("No frames received.")
        if args.demo and count == demo.COUNT:
            if seen != expected:
                raise RuntimeError(
                    f"Demo mismatch. Expected {sorted(expected)}, saw {sorted(seen)}"
                )
            print("PASS   All four marker types and grid locations matched.", file=sys.stderr)
    return 0


def main(argv=None):
    args = parse_args(argv)
    try:
        return run(args)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError, cv.error) as exc:
        print(f"pier-grid: {exc}", file=sys.stderr)
        return 1
