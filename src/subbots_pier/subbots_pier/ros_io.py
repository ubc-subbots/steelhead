"""ROS message conversion kept independent of ROS imports for bench testing."""

import time

import cv2 as cv
import numpy as np

from .api import PierDetector, render


def decode_raw(msg):
    """Read ROS Image bytes, including row padding, as contiguous BGR8."""
    enc = msg.encoding.lower()
    channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError(
            f"Unsupported image encoding {msg.encoding!r}. Use an 8-bit colour topic."
        )
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if min(h, w) < 2 or step < w * channels or buf.size != h * step:
        raise ValueError("Malformed ROS image dimensions, stride or byte count.")
    pix = buf.reshape(h, step)[:, : w * channels].reshape(h, w, channels)
    if enc == "bgr8":
        return np.ascontiguousarray(pix)
    code = {
        "rgb8": cv.COLOR_RGB2BGR,
        "bgra8": cv.COLOR_BGRA2BGR,
        "rgba8": cv.COLOR_RGBA2BGR,
        "mono8": cv.COLOR_GRAY2BGR,
    }[enc]
    return cv.cvtColor(pix, code)


def decode_compressed(msg):
    """Decode a standard JPEG or PNG CompressedImage, excluding depth."""
    encoded = np.frombuffer(msg.data, dtype=np.uint8)
    if "compresseddepth" in msg.format.lower() or not encoded.size:
        raise ValueError("Expected a non-empty JPEG or PNG colour image.")
    if encoded[:2].tobytes() != b"\xff\xd8" and encoded[:8].tobytes() != b"\x89PNG\r\n\x1a\n":
        raise ValueError("Expected a JPEG or PNG colour image.")
    frame = cv.imdecode(encoded, cv.IMREAD_COLOR)
    if frame is None:
        raise ValueError("Could not decode the compressed image.")
    return frame


def fill_image(msg, header, frame):
    msg.header = header
    msg.height, msg.width = frame.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = frame.tobytes()
    return msg


class RosAdapter:
    """One source at a time. Use the acquisition stamp when available."""

    def __init__(self, transport="raw"):
        if transport not in ("raw", "compressed"):
            raise ValueError("transport must be raw or compressed")
        self.decode = decode_raw if transport == "raw" else decode_compressed
        self.detector = PierDetector()
        self.previous = None

    def process(self, msg, *, publish_image=False, panel=False):
        sec = int(msg.header.stamp.sec)
        ns = int(msg.header.stamp.nanosec)
        frame_id = msg.header.frame_id
        if sec < 0 or not 0 <= ns < 1_000_000_000:
            raise ValueError("Invalid acquisition timestamp.")
        clock = "header" if (sec or ns) else "arrival"
        now = sec + ns * 1e-9 if clock == "header" else time.monotonic()
        source = (frame_id, clock)
        if self.previous is not None:
            old_source, old_time = self.previous
            if old_source != source or now < old_time:
                self.detector.reset()
            elif now == old_time:
                return None
        frame = self.decode(msg)
        result = self.detector.process(frame, now)
        self.previous = (source, now)
        payload = result.to_dict()
        payload["ros"] = {"frame_id": frame_id, "sec": sec, "nanosec": ns, "clock": clock}
        view = render(frame, result, panel=panel) if publish_image else None
        return payload, view
