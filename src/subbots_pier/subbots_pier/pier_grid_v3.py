#!/usr/bin/env python3
"""UBC Subbots | EDGE 2027 pier marker prototype. Python 3.9+.
Install: python3 -m pip install numpy opencv-python
Run:     python3 pier_grid_v3.py --source 0
Test:    python3 pier_grid_v3.py --demo
Replay:  python3 pier_grid_v3.py --source underwater_test.mp4
Input: camera index, local video, or stream URL supported by your OpenCV build.
No weights or network needed. Press Q to close after the run.

Keep the camera upright and unmirrored. A class is shown after several good
observations. Row 1 is above the horizontal divider and row 2 below.
The detector reads A-F above the cells, checks adjacent letters against grid
spacing, and can also use a whole wall. Show the top edge, letters and centre
divider together if possible. A confirmed location can persist for 0.6 s on the
same tracked plate through brief loss of the letters. The map shows current
detections only. A dash means there is no reliable grid position. A recent
label can bridge at most 0.23 seconds of missed detections if the image
patch still matches in each new frame.
No human selection or confirmation is used. This is a starting point for testing with printed
targets in the actual housing. The competition layout changes between runs.
The demo pans across an example layout. Camera 0 is a local bench
test. For the robot, pass the camera stream URL in place of 0. Start before
the attempt. Keep the pilot feed independent of this program.
"""

import argparse
import base64
import math
import threading
import time
import zlib
from pathlib import Path

import cv2 as cv
import numpy as np

# Binary ink masks, 40 x 40, from the four supplied white centres. To replace
# one, flatten a 40 x 40 mask (ink=1), packbits, zlib.compress, then b64encode.
DATA = {
    "Rust": "eNqNzbEJgDAUhOELFikdIaPEVZzEh4s4inESAyksDdikUM+niLVXfHDVD/yclwh0UwGYCgy3/eO5pTHMORuWVuGRQTKiI6UaFSv+xjHYXqnqgQFuVvxKeVmooXQCLmioFvzeBQl4QAg=",
    "Missing Bolt": "eNptzj0KgDAMBeAnGTK2o4NQj+ABCl7FkxSPlqPkCBk7WVuhKugbPgghP8CTsZEapTPctJK08M6WJnEZfqssS8fPnDFuZHAyCAh/Ia1dNgStExerdYJyjkHJkhNIoffx+wPgaMTP5hO8oCtc",
    "Marine Growth": "eNp1jiEOwCAMRT8hWd2wU+UaE4QzTSIqtuxiPQpHQCIHY2KGipe0/f+3wKxWCwXTlQeCs9pACmE6UaM7UcTDlMSwuQZYLR1570i93cfM5BqbThiowQGJm1c86Qhluv+H2N3f4pW84tRtx7ZMn8UDaSErEA==",
    "Dent": "eNpjYCATyAAx+/8PDAzy//8wMNT//8/A8P///wZGIHGAGUg8wEYwwogDIB0NDPb//zEw8P//ATQLyKMEAACTFTGf",
}
NAMES = list(DATA)
MASKS = [
    np.unpackbits(np.frombuffer(zlib.decompress(base64.b64decode(s)), dtype=np.uint8)).reshape(
        40, 40
    )
    * 255
    for s in DATA.values()
]
CORNERS = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
MIN_SIDE = 25  # nominal outer plate pixels, before perspective
SCORE = 0.76  # normalized correlation, NOT a probability
MARGIN = 0.115  # gap to the runner-up
SETTLE = 0.40  # seconds of support before showing a name


# Alternate masks extracted from the simulated wall. These are only the
# binary symbols, independent of their positions and their header letters.
ALT = {
    "Rust": "eNpjYCASFICIH0DM+AdIMP8DEuz/GPgY2P8/kGdg/v8DRPwBE3wMjP9BasBEPUgL+8cPQC2PQfx2qEYGBv7/QEPlgcQfIIsRQgAlGP+BCBCL4Yc8SLMdyGIZEMGBx3kAqvsnrQ==",
    "Missing Bolt": "eNpjYMAF2BtqGBjkD/wDEg9AxMP/INZ/GPcAUJb/gAW6LsYDDIw/2B8wMPawf2BgZOFHJph5QGI3mB8wMHxA18fcYAMyrx5uBypxoA7kIBucjmUAAG2aJEI=",
    "Marine Growth": "eNp1jjEOgEAIBJdcIp20FsY3WFoY33UlT+Mp94QrLQUuJjZSTMHC7gI/Q7ZPKHYIqJ2iaBcb2lYMPTFToOTO1ZOV/FiLVQFr38D+FzggrnyQO9a2ur3fUXyMjB4ZaV/DvsqLO9NCGF08CFj4U/cBg9Yvmg==",
}


def bank():
    variants = []
    for name, original in zip(NAMES, MASKS):
        packed = ALT.get(name, DATA[name])
        alternative = (
            np.unpackbits(
                np.frombuffer(zlib.decompress(base64.b64decode(packed)), dtype=np.uint8)
            ).reshape(40, 40)
            * 255
        )
        for mask in (original, alternative):
            for side in (36, 40, 44):
                z = cv.resize(mask, (side, side), interpolation=cv.INTER_LINEAR)
                if side < 40:
                    z = cv.copyMakeBorder(z, 2, 2, 2, 2, cv.BORDER_CONSTANT)
                if side > 40:
                    z = z[2:-2, 2:-2]
                z = cv.resize(
                    cv.GaussianBlur(z, (5, 5), 0.87), (20, 20), interpolation=cv.INTER_AREA
                )
                for r in range(4):
                    variants.append(np.ascontiguousarray(np.rot90(z, r)))
    return normalized(np.asarray(variants).reshape(-1, 400)).T.copy()


def normalized(x):
    x = x.astype(np.float32)
    x -= x.mean(axis=1, keepdims=True)
    return x / np.maximum(np.sqrt((x * x).sum(axis=1, keepdims=True)), 1e-5)


TEMPLATES = bank()


def classify(tile):
    # Rectified tile is 60 square. The coloured rim is about 1/6 per side.
    core = tile[10:50, 10:50]
    lo, hi = np.percentile(core, [8, 83])
    span = hi - lo
    if span < 27:
        return None
    # A light centre surrounded by a darker rim excludes plain grid squares.
    rim = [np.median(a[4:7, 12:48]) for a in (tile, tile[::-1], tile.T, tile.T[::-1])]
    if max(rim) > hi - max(6, span * 0.065):
        return None
    # A boxed letter may also have a dark border, but it is much thinner.
    edges = np.stack([a[2:9, 12:48] for a in (tile, tile[::-1], tile.T, tile.T[::-1])])
    if np.median(edges[:, :2]) > min(hi - 0.19 * span, np.median(rim) + 0.18 * span):
        return None
    if np.median(edges[:, 4:]) > hi - 0.12 * span:
        return None
    ink = np.clip((hi - core) * (255 / span), 0, 255).astype(np.uint8)
    # Clear a narrow margin where the frame bleeds into a small symbol.
    ink[:2] = ink[-2:] = 0
    ink[:, :2] = ink[:, -2:] = 0
    if not 0.09 < np.mean(ink > 132) < 0.51:
        return None
    ink = cv.resize(cv.GaussianBlur(ink, (3, 3), 0.80), (20, 20), interpolation=cv.INTER_AREA)
    pad = cv.copyMakeBorder(ink, 1, 1, 1, 1, cv.BORDER_CONSTANT)
    # Evaluate the same normalized correlation for all templates at once.
    shifts = np.lib.stride_tricks.sliding_window_view(pad, (20, 20))
    scores = cv.gemm(normalized(shifts.reshape(-1, 400)), TEMPLATES, 1, None, 0)
    scores = scores.reshape(-1, 4, 24).max(axis=(0, 2))
    i, j = np.argsort(scores)[-2:]
    if scores[j] < SCORE or scores[j] - scores[i] < MARGIN:
        return None
    return NAMES[j], scores[j]


def ordered(q):
    # Return corners in cyclic order, starting near top left.
    q = q.reshape(4, 2).astype("float32")
    if cv.contourArea(q, oriented=True) < 0:
        q = q[::-1]
    return np.roll(q, -int(np.argmin(q.sum(axis=1))), axis=0)


def thresholds(gray):
    return (
        cv.adaptiveThreshold(gray, 255, cv.ADAPTIVE_THRESH_MEAN_C, cv.THRESH_BINARY, 41, 6),
        cv.threshold(gray, 0, 255, cv.THRESH_BINARY + cv.THRESH_OTSU)[1],
    )


def coloured_rim(frame, H, tile):
    # Use the local black-to-white colour range to compensate for a uniform
    # water tint. A monochrome boxed letter has no distinct coloured rim.
    rgb = cv.warpPerspective(frame, H, (60, 60), borderMode=cv.BORDER_REPLICATE)
    core = rgb[12:48, 12:48]
    light = tile[12:48, 12:48]
    low, high = np.percentile(light, [9, 80])
    dark = core[light <= low].mean(axis=0)
    white = core[light >= high].mean(axis=0)
    delta = white - dark
    rims = np.array(
        [
            a[4:8, 12:48].mean(axis=(0, 1))
            for a in (rgb, rgb[::-1], rgb.transpose(1, 0, 2), rgb.transpose(1, 0, 2)[::-1])
        ]
    )
    offset = rims - dark
    proj = (offset @ delta) / max(float(delta @ delta), 1.0)
    error = np.linalg.norm(offset - proj[:, None] * delta, axis=1)
    return np.count_nonzero(error > max(10.0, 0.06 * np.linalg.norm(delta))) >= 3


def find_plates(gray, masks=None, frame=None):
    h, w = gray.shape
    masks = thresholds(gray) if masks is None else masks
    hits, seen = [], []
    for mask in masks:
        contours = cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[-2]
        for c in contours:
            area = cv.contourArea(c)
            if area < (0.62 * MIN_SIDE) ** 2 or area > w * h * 0.98:
                continue
            p = cv.approxPolyDP(c, 0.032 * cv.arcLength(c, True), True)
            reconstructed = len(p) != 4 or not cv.isContourConvex(p)
            if reconstructed:
                # A broken dark outline sometimes wraps back around the rim.
                # Use the hull only if the enclosed symbol also matches strongly.
                if len(p) < 5 or len(p) > 14:
                    continue
                hull = cv.convexHull(c)
                total = cv.contourArea(hull)
                if not 0.32 * total < area < total:
                    continue
                p = cv.approxPolyDP(hull, 0.05 * cv.arcLength(hull, True), True)
                if len(p) != 4:
                    continue
                area = total
            x, y, bw, bh = cv.boundingRect(p)
            if x < 1 or y < 1 or x + bw >= w or y + bh >= h:
                continue
            if not 0.42 < bw / bh < 2.35:
                continue
            q = ordered(p)
            edges = np.linalg.norm(q - np.roll(q, 1, axis=0), axis=1)
            if edges.min() < 0.45 * edges.max():
                continue
            if any(np.max(np.abs(q - other)) < 1.5 for other in seen):
                continue
            seen.append(q)
            # A contour may be the outer frame or the inner white square.
            for inset in (0, 10):
                size = math.sqrt(area) * 60 / (60 - 2 * inset)
                if size < MIN_SIDE:
                    continue
                target = CORNERS * (59 - 2 * inset) + inset
                H = cv.getPerspectiveTransform(q, target)
                tile = cv.warpPerspective(gray, H, (60, 60), borderMode=cv.BORDER_REPLICATE)
                result = classify(tile)
                if result:
                    outer = cv.perspectiveTransform((CORNERS * 59)[None], np.linalg.inv(H))[0]
                    if outer.min() < 0 or outer[:, 0].max() >= w or outer[:, 1].max() >= h:
                        continue
                    name, score = result
                    if reconstructed and score < 0.88:
                        continue
                    if (
                        frame is not None
                        and (reconstructed or score < 0.94)
                        and not coloured_rim(frame, H, tile)
                    ):
                        continue
                    hits.append((score, name, outer.mean(axis=0), size, outer))
    # One observation per plate. No assumption that types occur once each.
    found = []
    for hit in sorted(hits, key=lambda d: -d[0]):
        if all(np.linalg.norm(hit[2] - a[2]) > 0.46 * max(hit[3], a[3]) for a in found):
            found.append(hit)
    return found[:4]


def strips(mask):
    """Centrelines of unclipped, thin, approximately upright colour strips."""
    hh, ww = mask.shape
    for c in cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)[-2]:
        x, y, w, h = cv.boundingRect(c)
        if h < max(48, 0.14 * hh) or w > 0.55 * h:
            continue
        if x <= 1 or y <= 1 or x + w >= ww - 1 or y + h >= hh - 1:
            continue
        rect = cv.minAreaRect(c)
        short, long = sorted(rect[1])
        if not 0.024 * long < short < 0.145 * long or cv.contourArea(c) < 0.48 * long * short:
            continue
        box = cv.boxPoints(rect)
        order = box[np.argsort(box[:, 1])]
        yield order[:2].mean(axis=0), order[2:].mean(axis=0)


def divider(rows, x):
    # Fraction of samples darker than both flanks, within 6 px of prediction.
    a = rows[:, x - 6 : x + 7].min(axis=1)
    b = np.minimum(rows[:, x - 12 : x - 8].mean(1), rows[:, x + 9 : x + 13].mean(1))
    return np.mean(b - a > 12) > 0.50


def wall_map(frame, gray, masks):
    """Camera pixels -> grid units, or None. No previous pose is reused."""
    h, w = gray.shape
    # First use the wall outline and all six internal dividers. The borders
    # can lose their apparent colour in water. Assumes an upright, non-mirrored camera.
    for mask in masks:
        for c in cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[-2]:
            if not 0.04 * w * h < cv.contourArea(c) < 0.91 * w * h:
                continue
            q = cv.approxPolyDP(c, 0.02 * cv.arcLength(c, True), True)
            if len(q) != 4 or not cv.isContourConvex(q):
                continue
            q = ordered(q)
            if np.min(q) < 2 or q[:, 0].max() >= w - 2 or q[:, 1].max() >= h - 2:
                continue
            ax = np.linalg.norm(q - np.roll(q, -1, axis=0), axis=1)
            if not 1.7 < (ax[0] + ax[2]) / (ax[1] + ax[3]) < 4.25:
                continue
            H = cv.getPerspectiveTransform(q, CORNERS * np.float32([6, 2]))
            grid = cv.warpPerspective(gray, np.diag([80.0, 80.0, 1.0]) @ H, (480, 160))
            if divider(grid.T, 80) and all(divider(grid, c * 80) for c in range(1, 6)):
                return H
    # If the outline is broken, try the green and red end strips.
    scale = min(1.0, 1024 / w)
    small = (
        cv.resize(frame, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
        if scale < 1
        else frame
    )
    hsv = cv.cvtColor(small, cv.COLOR_BGR2HSV)
    green = cv.inRange(hsv, (35, 60, 32), (91, 255, 255))
    red = cv.inRange(hsv, (0, 65, 32), (16, 255, 255)) | cv.inRange(
        hsv, (164, 65, 32), (179, 255, 255)
    )
    left = list(strips(green))
    right = list(strips(red))
    for lt, lb in left:
        for rt, rb in right:
            height = (lb[1] + rb[1] - lt[1] - rt[1]) * 0.5
            if not 1.55 * height < rt[0] - lt[0] < 4.65 * height:
                continue
            pts = np.float32([lt, rt, rb, lb]) / scale
            if not cv.isContourConvex(pts):
                continue
            # 6 cm end bands centred 3 cm (0.06 cells) inside the wall.
            flat = np.float32([[0.06, 0], [5.94, 0], [5.94, 2], [0.06, 2]])
            H = cv.getPerspectiveTransform(pts, flat)
            grid = cv.warpPerspective(gray, np.diag([80.0, 80.0, 1.0]) @ H, (480, 160))
            if divider(grid.T, 80) and sum(divider(grid, c * 80) for c in range(1, 6)) >= 4:
                return H
    return None


def square(H, quad):
    if H is None:
        return None
    q = cv.perspectiveTransform(quad[None], H)[0]
    x, y = q.mean(axis=0)
    if not (0.15 < math.sqrt(cv.contourArea(q)) < 0.48 and 0 < x < 6 and 0 < y < 2):
        return None
    if min(abs(x - round(x)), abs(y - round(y))) < 0.12:
        return None
    return "ABCDEF"[int(x)] + str(1 + int(y))


# The six header letters are always upright relative to the grid. Recognize
# only this small alphabet. No external OCR application or weights are used.
ABC = "ABCDEF"


def glyph(ink):
    x, y, w, h = cv.boundingRect(ink)
    if not w or not h:
        return None
    a = cv.resize(ink[y : y + h, x : x + w], (24, 32), interpolation=cv.INTER_AREA)
    return cv.GaussianBlur(a, (5, 5), 1.05).ravel()


def make_letters():
    bank = []
    for char in ABC:
        group = []
        for font in (
            cv.FONT_HERSHEY_SIMPLEX,
            cv.FONT_HERSHEY_DUPLEX,
            cv.FONT_HERSHEY_PLAIN,
            cv.FONT_HERSHEY_COMPLEX,
            cv.FONT_HERSHEY_COMPLEX_SMALL,
        ):
            for weight in (2, 4, 7):
                pic = np.zeros((90, 100), np.uint8)
                scale = 45 / cv.getTextSize(char, font, 1, 1)[0][1]
                cv.putText(pic, char, (12, 67), font, scale, 255, weight, cv.LINE_AA)
                group.append(glyph(cv.threshold(pic, 100, 255, cv.THRESH_BINARY)[1]))
        # Straight-stroke lettering commonly used on the CAD model.
        strokes = {
            "A": [[(4, 51), (20, 5), (36, 51)], [(11, 32), (29, 32)]],
            "B": [
                [(6, 5), (6, 51), (29, 51), (36, 44), (36, 35), (28, 27), (6, 27)],
                [(6, 5), (28, 5), (35, 12), (35, 20), (28, 27)],
            ],
            "C": [[(36, 5), (6, 5), (6, 51), (36, 51)]],
            "D": [[(6, 5), (6, 51), (23, 51), (36, 38), (36, 17), (23, 5), (6, 5)]],
            "E": [[(36, 5), (6, 5), (6, 51), (36, 51)], [(6, 28), (32, 28)]],
            "F": [[(36, 5), (6, 5), (6, 51)], [(6, 28), (32, 28)]],
        }
        for thickness in (3, 5, 7):
            pic = np.zeros((58, 44), np.uint8)
            cv.polylines(pic, [np.int32(path) for path in strokes[char]], False, 255, thickness)
            group.append(glyph(pic))
        bank.extend(group)
    return normalized(np.asarray(bank)).T.copy()


LETTER_BANK = make_letters()


def header(gray, H):
    # Look just above the top rim, compensating for roll and perspective.
    # The resulting patch covers x=.11.. .89 and y=-.52.. .02 of a cell.
    A = np.array([[160, 0, -18], [0, 160, 83], [0, 0, 1]], np.float64)
    band = cv.warpPerspective(gray, A @ H, (124, 86), borderValue=255)
    lo, hi, _, _ = cv.minMaxLoc(band)
    if hi - lo < 25:
        return None
    best = np.full(6, -1.0)
    _, bit = cv.threshold(band, 0, 255, cv.THRESH_BINARY_INV + cv.THRESH_OTSU)
    for mask in (
        bit,
        cv.adaptiveThreshold(
            band, 255, cv.ADAPTIVE_THRESH_MEAN_C, cv.THRESH_BINARY_INV, 25, 12
        ),
    ):
        for c in cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[-2]:
            x, y, w, h = cv.boundingRect(c)
            if not (
                15 <= h <= 52
                and 0.32 * h <= w <= 1.4 * h
                and 28 <= x + 0.5 * w <= 96
                and 22 <= y + 0.5 * h <= 74
            ):
                continue
            if cv.contourArea(c, True) >= 0 or x == 0 or y == 0 or y + h >= 85 or x + w >= 123:
                continue
            region = mask[y : y + h, x : x + w]
            if not 0.11 < cv.countNonZero(region) / (w * h) < 0.86:
                continue
            g = glyph(region)
            if g is None:
                continue
            corr = (
                cv.gemm(normalized(g[None]), LETTER_BANK, 1, None, 0).reshape(6, -1).max(axis=1)
            )
            best = np.maximum(best, corr)
    if best.max() < 0:
        return None
    return best


def local_headers(gray, masks, hits):
    sizes = [hit[3] for hit in hits]
    low = max(38.0, 1.85 * min(sizes))
    high = 5.6 * max(sizes)
    seen = []
    candidates = []
    for mask in masks:
        contours = cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[-2]
        for c in contours:
            area = -cv.contourArea(c, oriented=True)
            if not low * low < area < high * high:
                continue
            poly = cv.approxPolyDP(c, 0.024 * cv.arcLength(c, True), True)
            if len(poly) != 4 or not cv.isContourConvex(poly):
                continue
            q = ordered(poly)
            if np.any(q.min(axis=0) < 1) or np.any(
                q.max(axis=0) >= np.array(gray.shape[::-1]) - 1
            ):
                continue
            edges = np.roll(q, -1, axis=0) - q
            lengths = np.linalg.norm(edges, axis=1)
            if lengths.min() < 0.49 * lengths.max() or np.any(
                np.abs(edges[[0, 2], 1]) > 0.47 * lengths[[0, 2]]
            ):
                continue
            if np.any(np.abs(edges[[1, 3], 0]) > 0.47 * lengths[[1, 3]]):
                continue
            side = math.sqrt(area)
            if any(np.max(np.abs(q - obj)) < 0.04 * side for obj in seen):
                continue
            seen.append(q)
            H = cv.getPerspectiveTransform(q, CORNERS)
            score = header(gray, H)
            if score is None:
                continue
            candidates.append((q, H, score))
    return candidates


def compatible(a, b):
    # In a left-to-right sequence, compare the letter spacing with the local
    # widths of the cells. A measured pitch is more useful than screen pixels.
    q1, i1 = a[:2]
    q2, i2 = b[:2]
    if i1 == i2:
        return False
    pitch = (q2.mean(0) - q1.mean(0)) / (i2 - i1)
    nominal = ((q1[1] + q1[2] - q1[0] - q1[3]) + (q2[1] + q2[2] - q2[0] - q2[3])) * 0.25
    return (
        pitch[0] > 0
        and abs(float(pitch[0] / nominal[0]) - 1) < 0.26
        and abs(float(pitch[1] - nominal[1])) * abs(i2 - i1) < 0.26 * nominal[0]
    )


def from_letters(gray, masks, hits):
    """Estimate the top row from visible lettered cells, including partial views."""
    readings = []
    for q, _, score in local_headers(gray, masks, hits):
        second, first = score.argsort()[-2:]
        gap = score[first] - score[second]
        if score[first] > 0.68 and gap > 0.047:
            readings.append((q, int(first), score[first], gap))
    if not readings or len(readings) > 12:
        return None
    # Keep a mutually consistent run of letters. Abstain on conflicting ties.
    groups = []
    for i, a in enumerate(readings):
        group = [i] + [j for j, b in enumerate(readings) if j != i and compatible(a, b)]
        if all(compatible(readings[j], readings[k]) for j in group for k in group if j < k):
            groups.append(tuple(sorted(group)))
    if not groups:
        return None
    longest = max(map(len, groups))
    options = set(k for k in groups if len(k) == longest)
    if len(options) != 1:
        return None
    chosen = [readings[k] for k in next(iter(options))]
    if len(chosen) == 1 and (chosen[0][2] < 0.79 or chosen[0][3] < 0.100):
        return None
    src, dst = [], []
    for q, i, _, _ in chosen:
        # Cell contours follow the white paper just inside the black lines.
        a = i + (0.113 if i == 0 else 0.016)
        b = i + (0.887 if i == 5 else 0.984)
        src.extend(q)
        dst.extend([[a, 0.02], [b, 0.02], [b, 0.98], [a, 0.98]])
    src, dst = np.float32(src), np.float32(dst)
    H, _ = cv.findHomography(src, dst, 0)
    if H is None or not np.isfinite(H).all():
        return None
    fitted = cv.perspectiveTransform(src[None], H)[0]
    if np.linalg.norm(fitted - dst, axis=1).max() > 0.13:
        return None
    # With two agreeing headers we can locate one more column either side,
    # even when a cell border is cut off by the camera at that edge.
    extra = 1 if len(chosen) > 1 else 0
    columns = [o[1] for o in chosen]
    left, right = min(columns) - extra, max(columns) + extra
    if not extra:
        for j in (columns[0] - 1, columns[0] + 1):
            if not 0 <= j < 6:
                continue
            shift = np.float64([[1, 0, -j], [0, 1, 0], [0, 0, 1]])
            s = header(gray, shift @ H)
            if s is not None and s[j] > 0.71 and s[j] - np.max(np.delete(s, j)) > 0.06:
                left, right = min(j, left), max(j, right)
    return H, left, right


def header_pair_location(gray, masks, hits, needs):
    """For clipped cells, require an ordered pair of letters and physical lines."""
    # Typically only needed at high zoom when no complete cell fits in view.
    letters = []
    low = max(9, 0.25 * min(t[3] for t in hits))
    high = 1.04 * max(t[3] for t in hits)
    max_y = max(t[2][1] for t in hits) - low * 1.8
    for mask in masks:
        for c in cv.findContours(cv.bitwise_not(mask), cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[
            -2
        ]:
            x, y, w, h = cv.boundingRect(c)
            if not (
                low <= h <= high
                and 0.35 * h < w < 1.38 * h
                and 0 < y
                and y + h / 2 < max_y
                and x > 0
            ):
                continue
            if cv.contourArea(c, True) >= 0 or x + w >= gray.shape[1]:
                continue
            if any(
                np.linalg.norm(np.array([x + w / 2, y + h / 2]) - t[0]) < 0.3 * h
                for t in letters
            ):
                continue
            ink = cv.bitwise_not(mask[y : y + h, x : x + w])
            if not 0.10 < cv.countNonZero(ink) / (w * h) < 0.85:
                continue
            g = glyph(ink)
            if g is None:
                continue
            scores = (
                cv.gemm(normalized(g[None]), LETTER_BANK, 1, None, 0).reshape(6, -1).max(axis=1)
            )
            j, i = scores.argsort()[-2:]
            if h < 26:
                crop = gray[y : y + h, x : x + w]
                up = cv.resize(crop, (4 * w, 4 * h), interpolation=cv.INTER_CUBIC)
                soft = glyph(cv.threshold(up, 0, 255, cv.THRESH_BINARY_INV + cv.THRESH_OTSU)[1])
                if soft is not None:
                    res = (
                        cv.gemm(normalized(soft[None]), LETTER_BANK, 1, None, 0)
                        .reshape(6, -1)
                        .max(axis=1)
                    )
                    scores = np.maximum(scores, res)
                    j, i = scores.argsort()[-2:]
            if scores[i] > 0.745 and scores[i] - scores[j] > 0.054:
                letters.append((np.float32([x + w / 2, y + h / 2]), int(i), h))
    answers = [set() for hit in hits]
    if len(letters) > 18:
        return answers
    for pa, ia, ha in letters:
        for pb, ib, hb in letters:
            if ib <= ia or not 0.64 < ha / hb < 1.58:
                continue
            axis = (pb - pa) / (ib - ia)
            pitch = np.linalg.norm(axis)
            if not (axis[0] > 0.94 * pitch and 3.4 < pitch / ((ha + hb) / 2) < 9.0):
                continue
            down = np.float32([-axis[1], axis[0]])
            R = np.vstack((axis, down)) / pitch**2
            # Coordinates in units of one column, relative to the first letter.
            for k in needs:
                _, _, _, size, quad = hits[k]
                if not 1.95 < pitch / size < 4.95:
                    continue
                u, v = R @ (quad.mean(0) - pa)
                nearest = round(float(u))
                side = nearest < 0 or nearest > ib - ia
                if not (
                    -1 <= nearest <= ib - ia + 1
                    and 0 <= ia + nearest < 6
                    and abs(u - nearest) < (0.19 if side else 0.32)
                    and 0.24 < v < 2.63
                ):
                    continue
                # Sample a narrow band under the relevant header for the
                # top rail and the centre divider. The image midpoint is never used.
                center = pa + nearest * axis
                A = np.eye(3)
                A[:2, :2] = 100 * R
                A[:2, 2] = [40.0, 0.0] - 100 * R @ center
                patch = cv.warpPerspective(gray, A, (81, 185), borderMode=cv.BORDER_REPLICATE)

                # Look for a dark line across most of the cell with light flanks.
                def rail(a, b):
                    sm = cv.erode(patch, np.ones((5, 1), np.uint8))
                    depth = (
                        np.minimum(patch[a - 8 : b - 8], patch[a + 8 : b + 8]).astype("float32")
                        - sm[a:b]
                    )
                    fractions = (depth > 19).mean(axis=1)
                    best = int(np.argmax(fractions))
                    return (a + best) / 100 if fractions[best] > 0.57 else None

                start = rail(10, 39)
                if start is None:
                    # In some renderings the top edge is light on light. Find
                    # the central dark divider directly from header spacing.
                    mid = rail(89, 146)
                    if mid is None:
                        continue
                    start = 0.17
                else:
                    mid = rail(int(100 * start) + 68, min(176, int(100 * start) + 140))
                row = None
                if mid is not None:
                    y = (v - start) / (mid - start)
                    if 0.13 < y < 0.87:
                        row = 1
                    elif 1.13 < y < 1.87:
                        row = 2
                elif not side and 0.20 < v - start < 0.66:
                    # The view can end halfway down row one at high zoom.
                    row = 1
                if row:
                    answers[k].add(ABC[ia + nearest] + str(row))
    return answers


def detect(frame):
    gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    masks = thresholds(gray)
    hits = find_plates(gray, masks, frame)
    H = wall_map(frame, gray, masks) if hits else None
    low, high = 0, 5
    if H is None and hits:
        partial = from_letters(gray, masks, hits)
        if partial is not None:
            H, low, high = partial
    locations = []
    for _, name, centre, size, quad in hits:
        cell = square(H, quad)
        if cell and not low <= ABC.index(cell[0]) <= high:
            cell = None
        locations.append((name, centre, size, quad, cell))
    needs = [idx for idx, item in enumerate(locations) if not item[-1]]
    if needs and (low != 0 or high != 5 or H is None):
        labels = header_pair_location(gray, masks, hits, needs)
        for k in needs:
            if len(labels[k]) == 1:
                locations[k] = locations[k][:4] + (labels[k].pop(),)
    return locations


class Tracker:
    """Keep hypotheses private until a marker has a consistent local history."""

    def __init__(self):
        self.tracks = []

    def update(self, hits, now):
        visible = []
        old = [t for t in self.tracks if now - t["last"] <= 0.25]
        new = []
        for name, point, size, quad, cell in hits:
            options = [
                (np.linalg.norm(point - t["p"]) / size, i)
                for i, t in enumerate(old)
                if 0.58 < size / t["size"] < 1.72
            ]
            distance, idx = min(options, default=(1.0, None))
            t = old.pop(idx) if distance < 0.60 else None
            if t is None or t["name"] != name:
                t = dict(name=name, since=now, count=0, cell=None, cellstart=now)
            if cell:
                if t["cell"] != cell or now - t.get("fixed", now) > 0.6:
                    t.update(cell=cell, cellstart=now, evidence=0, confirmed=False)
                t.update(fixed=now, evidence=t["evidence"] + 1)
                t["confirmed"] = t["evidence"] >= 3 and now - t["cellstart"] >= 0.25
            elif (
                not t.get("confirmed", False)
                or now - t.get("fixed", now) > 0.6
                or now - t.get("last", now) > 0.18
                or distance > 0.35
            ):
                t.update(cell=None, confirmed=False)
            t.update(p=point, size=size, last=now, count=t["count"] + 1)
            new.append(t)
            if now - t["since"] >= SETTLE and t["count"] >= 5:
                show_cell = t["cell"] if t.get("confirmed", False) else None
                visible.append((name, show_cell, quad))
        # Never paint a stale label after a plate is lost.
        self.tracks = new + old
        return visible


class LiveDisplay:
    """Bridge a brief missed outline only while the same patch is still visible."""

    def __init__(self):
        self.tracker = Tracker()
        self.recent = []

    def update(self, frame, now, hits=None):
        if hits is None:
            hits = detect(frame)
        visible = self.tracker.update(hits, now)
        gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        height, width = gray.shape
        fresh = []
        for name, cell, q in visible:
            x, y, w, h = cv.boundingRect(q)
            if min(w, h) >= 25 and max(w, h) < 600:
                fresh.append((name, cell, q, now, x, y, gray[y : y + h, x : x + w].copy()))
        for name, cell, q, last, x, y, old in self.recent:
            if len(visible) >= 4 or now - last > 0.23:
                continue
            h, w = old.shape
            nearby = [
                pt
                for _, pt, sz, _, _ in hits
                if np.linalg.norm(q.mean(0) - pt) < max(w, h) * 0.75
            ]
            if nearby:
                continue
            d = min(68, round(min(w, h) * 0.45))
            left, top = max(0, x - d), max(0, y - d)
            patch = gray[top : min(height, y + h + d), left : min(width, x + w + d)]
            if patch.shape[0] < h or patch.shape[1] < w:
                continue
            corr = cv.matchTemplate(patch, old, cv.TM_CCOEFF_NORMED)
            _, strength, _, pos = cv.minMaxLoc(corr)
            if strength < 0.86:
                continue
            nx, ny = pos[0] + left, pos[1] + top
            shifted = q + np.float32([nx - x, ny - y])
            # A match cannot extend the time limit or establish a new label.
            visible.append((name, cell, shifted))
            fresh.append((name, cell, shifted, last, nx, ny, old))
        self.recent = fresh
        return visible


def overlay(frame, visible):
    out = frame.copy()
    h, w = out.shape[:2]
    font = cv.FONT_HERSHEY_SIMPLEX
    boxes = []
    for name, cell, q in sorted(visible, key=lambda v: v[2][:, 0].mean()):
        label = name + ("  " + cell if cell else "")
        x, y, bw, bh = cv.boundingRect(q)
        pad = 4
        x0, x1 = max(0, x - pad), min(w - 1, x + bw + pad)
        y0, y1 = max(0, y - pad), min(h - 1, y + bh + pad)
        accent = (68, 245, 216)
        cv.rectangle(out, (x0, y0), (x1, y1), (34, 28, 10), 4, cv.LINE_AA)
        cv.rectangle(out, (x0, y0), (x1, y1), accent, 2, cv.LINE_AA)
        scale = min(1.0, max(0.46, w / 1650))
        lw = 2 if scale >= 0.67 else 1
        (tw, th), bl = cv.getTextSize(label, font, scale, lw)
        width, high = tw + 16, th + bl + 12
        left = max(0, min(w - width, x + bw // 2 - width // 2))
        for top in (y0 - high - 3, y1 + 3, y0 - high * 2 - 6, y1 + high + 6):
            if top < 0 or top + high >= h:
                continue
            if all(
                left + width < l or left > r or top + high < u or top > b
                for l, u, r, b in boxes
            ):
                break
        else:
            top = max(0, min(y0, h - high))
        boxes.append((left, top, left + width, top + high))
        cv.rectangle(out, (left, top), (left + width, top + high), (37, 29, 13), -1)
        cv.rectangle(out, (left, top), (left + 3, top + high), accent, -1)
        cv.putText(
            out, label, (left + 9, top + th + 5), font, scale, (255, 255, 255), lw, cv.LINE_AA
        )
    return out


# Colors are display keys, independent of the colour measured in the video.
KEYS = {
    "Rust": (61, 157, 250),
    "Missing Bolt": (250, 175, 195),
    "Marine Growth": (143, 222, 98),
    "Dent": (113, 120, 255),
}


def readout(frame, visible):
    """Live map in a separate strip so the camera image remains unobstructed."""
    w = frame.shape[1]
    unit = max(0.66, min(1.55, w / 1024))
    rows = int(122 * unit)
    panel = np.full((rows, w, 3), (38, 27, 15), np.uint8)
    line = (81, 68, 51)
    bright = (252, 248, 241)
    soft = (211, 196, 177)
    font = cv.FONT_HERSHEY_SIMPLEX

    def label(text, x, y, s=0.52, col=bright, centre=False, weight=1):
        scale = s * unit
        thickness = 2 if scale >= 0.59 and weight > 1 else 1
        start = int(x * unit)
        if centre:
            start -= cv.getTextSize(text, font, scale, thickness)[0][0] // 2
        cv.putText(panel, text, (start, int(y * unit)), font, scale, col, thickness, cv.LINE_AA)

    def block(x1, y1, x2, y2, color):
        cv.rectangle(
            panel,
            (round(x1 * unit), round(y1 * unit)),
            (round(x2 * unit), round(y2 * unit)),
            color,
            -1,
        )

    # Left is the physical wall. Each occupied cell shows the short grid code.
    ids = {}
    for name, cell, _ in visible:
        if cell:
            ids[cell] = name
    for r in range(2):
        label(str(r + 1), 19, 53 + r * 39, 0.54, soft, True)
        for c, ch in enumerate(ABC):
            key = ch + str(r + 1)
            x, y = 36 + c * 48, 30 + r * 39
            if r == 0:
                label(ch, x + 22, 21, 0.49, soft, True)
            block(x, y, x + 44, y + 34, KEYS[ids[key]] if key in ids else line)
            if key in ids:
                label(key, x + 22, y + 23, 0.57, (34, 23, 12), True, 2)
    block(340, 16, 341, 106, line)
    listed = sorted(visible, key=lambda v: (v[1] or "Z", v[0]))
    if not listed:
        label("PIER GRID", 365, 51, 0.59, bright, False, 2)
        label("Keep the letters and row divider in view", 365, 81, 0.53, soft)
    else:
        unknown = False
        for k, (name, cell, _) in enumerate(listed):
            x = 365 + ((w / unit - 365) / 2) * (k % 2)
            y = 18 + 42 * (k // 2)
            block(x, y, x + 55, y + 33, KEYS[name])
            label(cell or "--", x + 27, y + 23, 0.58, (34, 23, 12), True, 2)
            label(name, x + 67, y + 23, 0.56, bright)
            unknown |= cell is None
        if unknown:
            label("For grid position, show letters and the row divider", 365, 113, 0.45, soft)
    return np.vstack([frame, panel])


def screen(frame, visible):
    out = overlay(frame, visible)
    if out.shape[1] < 680:
        out = cv.resize(out, (680, round(680 * out.shape[0] / out.shape[1])))
    return readout(out, visible)


def demo(seed=0):
    """Randomised six-by-two test chart. Only the rendered pixels reach the detector."""
    rng = np.random.default_rng(0 if seed is None else seed)
    chart = np.full((570, 1260, 3), (154, 112, 37), np.uint8)
    cv.rectangle(chart, (60, 54), (1200, 492), (244, 244, 244), -1)
    x, y, d = 90, 110, 180
    for c in range(7):
        cv.line(chart, (x + c * d, y), (x + c * d, y + 2 * d), (16, 16, 16), 4)
        if c < 6:
            cv.putText(
                chart, "ABCDEF"[c], (x + c * d + 78, 97), 0, 1.14, (15, 15, 15), 2, cv.LINE_AA
            )
    for r in range(3):
        cv.line(chart, (x, y + r * d), (x + 6 * d, y + r * d), (16, 16, 16), 4)
        if r < 2:
            cv.putText(
                chart, str(r + 1), (64, y + r * d + 103), 0, 1, (15, 15, 15), 2, cv.LINE_AA
            )
    cv.rectangle(chart, (x, y), (x + 21, y + 2 * d), (44, 143, 25), -1)
    cv.rectangle(chart, (x + 6 * d - 21, y), (x + 6 * d, y + 2 * d), (33, 30, 210), -1)
    colours = [(32, 130, 245), (148, 46, 97), (44, 143, 25), (33, 30, 210)]
    truth = {}
    layout = (9, 4, 8, 1) if seed is None else rng.choice(12, 4, replace=False)
    for i, cell in enumerate(layout):
        c, r = cell % 6, cell // 6
        truth[NAMES[i]] = "ABCDEF"[c] + str(r + 1)
        u, v = x + d * c + 90, y + d * r + 90
        cv.rectangle(chart, (u - 27, v - 27), (u + 27, v + 27), (8, 8, 8), -1)
        cv.rectangle(chart, (u - 25, v - 25), (u + 25, v + 25), colours[i], -1)
        m = np.rot90(MASKS[i], int(rng.integers(4)) if seed is not None else 0)
        white = 255 - cv.resize(m, (36, 36), interpolation=cv.INTER_AREA)
        chart[v - 18 : v + 18, u - 18 : u + 18] = white[:, :, None]
    return chart, truth


def capture_frames(source):
    """Pace file playback separately. With live video, drop old frames."""
    local = "://" not in source and Path(source).is_file()
    cap = cv.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        raise SystemExit("Cannot open video. Check the camera index, permission or stream URL.")
    if source.isdigit():
        cap.set(cv.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, 720)
    if local:
        try:
            fps = cap.get(cv.CAP_PROP_FPS)
            if not 0 < fps <= 240:
                fps = 30.0
            index = 0
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                yield frame, index / fps, False
                index += 1
        finally:
            cap.release()
        return
    # The reader never queues stale camera images behind the classifier.
    stop = threading.Event()
    changed = threading.Event()
    latest = [None]

    def read():
        try:
            while not stop.is_set():
                ok, im = cap.read()
                if not ok:
                    break
                latest[0] = (im, time.monotonic())
                changed.set()
        finally:
            cap.release()
            latest[0] = None
            changed.set()

    thread = threading.Thread(target=read, daemon=True)
    start = time.monotonic()
    thread.start()
    previous = None
    try:
        while changed.wait(timeout=1.5):
            changed.clear()
            value = latest[0]
            if value is None:
                break
            im, stamp = value
            if stamp != previous:
                yield im, stamp - start, True
                previous = stamp
        print("Camera stopped or timed out.")
    finally:
        stop.set()
        thread.join(timeout=0.25)


def main():
    parser = argparse.ArgumentParser(
        description="Show stable EDGE pier markers on the team screen."
    )
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--source", default="0", help="Camera number, video path or stream URL")
    source.add_argument(
        "--demo", action="store_true", help="Pan from columns A-D to C-F on a practice wall"
    )
    parser.add_argument(
        "--headless", action="store_true", help="Log results only, no judge display"
    )
    args = parser.parse_args()
    cv.setNumThreads(2)
    if args.demo:
        sample, truth = demo(None)
        demo_results = set()

        def walk():
            for i in range(120):
                x = 50 + round(360 * min(1, max(0, (i - 45) / 30)))
                yield sample[:, x : x + 800], i / 15, False

        frames = walk()
    else:
        frames = capture_frames(args.source)
    tracker = LiveDisplay()
    prev = []
    window = "Subbots | Pier grid v3"
    start = time.monotonic()
    count = 0
    opened = False
    try:
        for frame, now, live in frames:
            if not args.headless and not count:
                try:
                    cv.namedWindow(window, cv.WINDOW_NORMAL)
                    opened = True
                except cv.error as exc:
                    raise SystemExit(
                        "A desktop window needs opencv-python. For a console test use --headless."
                    ) from exc
                h, w = screen(frame, []).shape[:2]
                scale = min(1400 / w, 830 / h, 1.0)
                cv.resizeWindow(window, round(w * scale), round(h * scale))
            count += 1
            visible = tracker.update(frame, now)
            if args.demo:
                demo_results.update((n, c) for n, c, _ in visible if c)
            current = sorted(n + ("  " + c if c else "  [grid unknown]") for n, c, _ in visible)
            if current != prev:
                print(f"{now:6.2f}s   " + ("   |   ".join(current) or "-"), flush=True)
                prev = current
            if not args.headless:
                cv.imshow(window, screen(frame, visible))
                delay = 1 if live else max(1, round(1000 * (start + now - time.monotonic())))
                if cv.waitKey(delay) & 255 in (ord("q"), ord("Q"), 27):
                    break
        if not count:
            raise SystemExit("No frames received.")
        if args.demo and count == 120:
            if demo_results != set(truth.items()):
                raise SystemExit(
                    "Test chart mismatch. Check your OpenCV and NumPy installation."
                )
            print("Demo passed on all four test symbols and squares.")
    finally:
        frames.close()
        if opened:
            cv.destroyAllWindows()


if __name__ == "__main__":
    main()
