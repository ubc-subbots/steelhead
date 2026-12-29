"""ROS wire-format tests. No ROS daemon or camera is required."""

import unittest
from types import SimpleNamespace as NS
import cv2 as cv
import numpy as np
from subbots_pier.ros_io import RosAdapter, decode_raw, decode_compressed, fill_image
from subbots_pier.pier_grid_v3 import demo


def make_msg(bgr, sec=1, ns=0):
    header = NS(frame_id="front", stamp=NS(sec=sec, nanosec=ns))
    return fill_image(NS(), header, bgr)


class TestAdapter(unittest.TestCase):
    def test_padding_and_channel_order(self):
        im = np.array([[[12, 30, 40], [255, 34, 20]], [[1, 2, 3], [7, 8, 9]]], np.uint8)
        msg = make_msg(im)
        np.testing.assert_array_equal(decode_raw(msg), im)
        msg.encoding = "rgb8"
        msg.data = b"".join(row[:, ::-1].tobytes() + b"xx" for row in im)
        msg.step = 8
        np.testing.assert_array_equal(decode_raw(msg), im)
        msg.step = 5
        with self.assertRaises(ValueError):
            decode_raw(msg)

    def test_reject_depth_and_invalid_codec(self):
        msg = make_msg(np.zeros((3, 3, 3), np.uint8))
        msg.encoding = "16UC1"
        with self.assertRaises(ValueError):
            decode_raw(msg)
        with self.assertRaises(ValueError):
            decode_compressed(NS(format="h264", data=b"garbage"))
        with self.assertRaises(ValueError):
            RosAdapter("h264")

    def test_stamps_and_stream_changes(self):
        a = RosAdapter()
        msg = make_msg(np.zeros((64, 64, 3), np.uint8), sec=10, ns=72)
        result, img = a.process(msg, publish_image=True)
        self.assertEqual(
            result["ros"], {"frame_id": "front", "sec": 10, "nanosec": 72, "clock": "header"}
        )
        self.assertEqual(img.shape, (64, 64, 3))
        self.assertIsNone(a.process(msg))
        msg.header.stamp.sec = 9
        self.assertEqual(a.process(msg)[0]["sequence"], 0)
        msg.header.frame_id = "other"
        self.assertEqual(a.process(msg)[0]["sequence"], 0)
        msg.header.stamp.sec = msg.header.stamp.nanosec = 0
        self.assertEqual(a.process(msg)[0]["ros"]["clock"], "arrival")

    def test_compressed_colour_feeds(self):
        frame = demo(None)[0][:, 410:1210]
        for ext in (".jpg", ".png"):
            success, encoded = cv.imencode(ext, frame)
            self.assertTrue(success)
            msg = make_msg(frame)
            msg.format = ext[1:]
            msg.data = encoded.tobytes()
            result = None
            adapter = RosAdapter("compressed")
            for k in range(7):
                msg.header.stamp.nanosec = k * 80_000_000
                result, view = adapter.process(msg)
            self.assertIsNone(view)
            self.assertEqual({d["cell"] for d in result["detections"]}, {"C2", "D2", "E1"})


if __name__ == "__main__":
    unittest.main()
