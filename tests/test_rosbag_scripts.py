#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "numpy",
#   "opencv-python-headless",
#   "rosbags>=0.11,<0.12",
# ]
# ///
"""Tests of the scripts that extract images from ROS bags, on small generated bags."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from rosbags.rosbag1 import Writer as Writer1
from rosbags.rosbag2 import StoragePlugin, Writer as Writer2
from rosbags.typesys import Stores, get_typestore

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))
import rosbag_images  # noqa: E402

MS = 10**6
START = 1_700_000_000 * 10**9
PERIOD = 50 * MS
BGR = (40, 90, 200)


def color_image(_value=0):
    img = np.full((24, 32, 3), BGR, np.uint8)
    img[:8, :8] = _value
    return img


class BagWriter:
    """Writes the same images in a ROS1 or ROS2 bag."""

    def __init__(self, _path, _ros, _storage=StoragePlugin.SQLITE3):
        self.ros = _ros
        self.store = get_typestore(Stores.ROS1_NOETIC if _ros == 1 else Stores.ROS2_HUMBLE)
        self.bag = Writer1(_path) if _ros == 1 else Writer2(_path, version=9, storage_plugin=_storage)
        self.bag.open()
        self.connections = {}

    def write(self, _topic, _msgtype, _stamp, _bag_stamp=None, **_fields):
        types = self.store.types
        time = types["builtin_interfaces/msg/Time"](sec=_stamp // 10**9, nanosec=_stamp % 10**9)
        seq = {"seq": 0} if self.ros == 1 else {}
        msg = types[_msgtype](header=types["std_msgs/msg/Header"](stamp=time, frame_id="cam", **seq), **_fields)
        if _topic not in self.connections:
            self.connections[_topic] = self.bag.add_connection(_topic, _msgtype, typestore=self.store)
        serialize = self.store.serialize_ros1 if self.ros == 1 else self.store.serialize_cdr
        self.bag.write(self.connections[_topic], _bag_stamp or max(_stamp, START), serialize(msg, _msgtype))

    def write_raw(self, _topic, _stamp, _img, _encoding="bgr8", _padding=0, _bag_stamp=None, _bigendian=0):
        rows = np.frombuffer(_img.tobytes(), np.uint8).reshape(_img.shape[0], -1)
        rows = np.pad(rows, ((0, 0), (0, _padding)), constant_values=255)
        self.write(_topic, rosbag_images.IMAGE, _stamp, _bag_stamp, height=_img.shape[0], width=_img.shape[1],
                   encoding=_encoding, is_bigendian=_bigendian, step=rows.shape[1], data=rows.reshape(-1))

    def write_compressed(self, _topic, _stamp, _img):
        self.write(_topic, rosbag_images.COMPRESSED_IMAGE, _stamp, format="bgr8; jpeg compressed bgr8",
                   data=cv2.imencode(".jpg", _img)[1].reshape(-1))


class TestScripts(unittest.TestCase):

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.out = self.dir / "out"

    def run_script(self, _ros, _bags, *_args, code=0):
        res = subprocess.run([sys.executable, SCRIPTS / f"extract_ros{_ros}_bag.py", *_bags, *_args],
                             capture_output=True, text=True)
        self.assertEqual(res.returncode, code, res.stdout + res.stderr)
        self.assertNotIn("Traceback", res.stderr)
        return res.stdout + res.stderr

    def extract(self, _ros, _bags, *_args, topics=("/left", "/right"), code=0):
        return self.run_script(_ros, _bags, "--topics", *topics, "--output", self.out, *_args, code=code)

    def names(self, _cam):
        return sorted(path.name for path in (self.out / f"cam{_cam}").iterdir())

    def stereo_bag(self, _name="bag", _offset=0, _ros=1, _nb=20, _left_drops=(), _right_drops=()):
        """Each image contains its index, to check that the right ones are matched."""
        path = self.dir / _name
        writer = BagWriter(path, _ros)
        for i in range(_nb):
            if i not in _left_drops:
                writer.write_raw("/left", START + i * PERIOD, color_image(10 * i))
            if i not in _right_drops:
                writer.write_raw("/right", START + i * PERIOD + _offset, color_image(10 * i))
        writer.bag.close()
        return path

    def check_pairs(self, _nb):
        common = set(self.names(0)) & set(self.names(1))
        self.assertEqual(len(common), _nb)
        for name in common:
            left, right = (cv2.imread(str(self.out / cam / name)) for cam in ("cam0", "cam1"))
            np.testing.assert_array_equal(left, right)

    def test_formats(self):
        for ros, storage in ((1, None), (2, StoragePlugin.SQLITE3), (2, StoragePlugin.MCAP)):
            with self.subTest(ros=ros, storage=storage):
                path = self.dir / f"bag_{ros}_{storage}"
                writer = BagWriter(path, ros, storage)
                # A raw topic and a compressed one: the file names must be the same
                for i in range(5):
                    writer.write_raw("/left", START + i * PERIOD, color_image())
                    writer.write_compressed("/right/compressed", START + i * PERIOD, color_image())
                writer.bag.close()

                listing = self.run_script(ros, [path])
                self.assertIn("/left  (sensor_msgs/msg/Image, 5 messages)", listing)
                self.assertIn("/right/compressed", listing)

                self.out = self.dir / f"out_{ros}_{storage}"
                self.extract(ros, [path], topics=("left", "/right/compressed"))
                self.assertEqual(self.names(0), [f"{START + i * PERIOD}.png" for i in range(5)])
                self.assertEqual(self.names(0), self.names(1))
                for cam in ("cam0", "cam1"):
                    img = cv2.imread(str(self.out / cam / self.names(0)[0]))
                    np.testing.assert_allclose(img[20, 20], BGR, atol=3)

    def test_dropped_frames(self):
        for ros in (1, 2):
            with self.subTest(ros=ros):
                self.out = self.dir / f"out_{ros}"
                bag = self.stereo_bag(f"bag_{ros}", _offset=-MS // 2, _ros=ros, _left_drops=(0, 7), _right_drops=(3, 4))
                self.extract(ros, [bag])
                self.assertEqual((len(self.names(0)), len(self.names(1))), (18, 18))
                self.check_pairs(16)

    def test_not_synchronized(self):
        bag = self.stereo_bag(_offset=5 * MS)
        log = self.extract(1, [bag])
        self.assertIn("median 5.000 ms", log)
        self.assertIn("not simultaneous", log)
        self.check_pairs(0)

        self.out = self.dir / "tolerant"
        self.assertNotIn("WARNING", self.extract(1, [bag], "--sync-tolerance", "6"))
        self.check_pairs(20)

        self.out = self.dir / "too_tolerant"
        self.assertIn("half the period", self.extract(1, [bag], "--sync-tolerance", "25", code=1))

    def test_rate(self):
        # Without the pair selection, the first image of each half second would have no counterpart
        bag = self.stereo_bag(_right_drops=(0, 10))
        self.extract(1, [bag], "--rate", "2")
        self.assertEqual(self.names(0), self.names(1))
        self.check_pairs(2)

    def test_missing_stamps(self):
        path = self.dir / "bag"
        writer = BagWriter(path, 1)
        for i in range(5):
            writer.write_raw("/left", START + i * PERIOD + 123, color_image(), _bag_stamp=START + i * PERIOD)
            writer.write_raw("/right", 0, color_image(), _bag_stamp=START + i * PERIOD)
        writer.bag.close()
        self.assertIn("no timestamp in the headers of /right", self.extract(1, [path]))
        self.assertEqual(self.names(0), [f"{START + i * PERIOD}.png" for i in range(5)])
        self.check_pairs(5)

    def test_several_bags(self):
        path = self.dir / "other"
        writer = BagWriter(path, 1)
        for i in range(20, 25):
            writer.write_raw("/left", START + i * PERIOD, color_image())
        writer.bag.close()
        self.extract(1, [self.stereo_bag(), path])
        self.assertEqual((len(self.names(0)), len(self.names(1))), (25, 20))

    def test_errors(self):
        bag = self.stereo_bag()
        self.assertIn("no image in the topic /top", self.extract(1, [bag], topics=("/left", "/top"), code=1))
        self.assertIn("ERROR", self.extract(1, [self.dir / "missing.bag"], code=1))
        self.extract(1, [bag])
        self.assertIn("already contains images", self.extract(1, [bag], code=1))
        self.extract(1, [bag], "--overwrite", topics=("/left",))
        self.assertEqual((len(self.names(0)), len(self.names(1))), (20, 0))
        # Never delete the files that do not come from the scripts
        (self.out / "cam1" / "image.png").touch()
        self.assertIn("other files", self.extract(1, [bag], "--overwrite", code=1))
        self.assertEqual((len(self.names(0)), self.names(1)), (20, ["image.png"]))

        path = self.dir / "depth"
        writer = BagWriter(path, 1)
        writer.write_raw("/depth", START, np.zeros((4, 4), np.float32), "32FC1")
        writer.bag.close()
        self.out = self.dir / "depth_out"
        self.assertIn("32FC1", self.extract(1, [path], topics=("/depth",), code=1))

    def test_interrupted(self):
        path = self.dir / "bag"
        writer = BagWriter(path, 1)
        img = np.random.default_rng(0).integers(0, 255, (1500, 2000, 3), np.uint8)
        for i in range(30):
            writer.write_raw("/left", START + i * PERIOD, img)
        writer.bag.close()
        process = subprocess.Popen([sys.executable, "-u", SCRIPTS / "extract_ros1_bag.py", path, "--topics", "/left",
                                    "--output", self.out], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for line in process.stdout:
            if line.startswith("  1 / 30"):
                process.terminate()
        process.stdout.close()
        self.assertEqual(process.wait(), 1)
        self.assertEqual(self.names(0), [])

    def test_encodings(self):
        bgr = np.full((8, 8, 3), BGR, np.uint8)
        gray = np.arange(64, dtype=np.uint8).reshape(8, 8)
        bayer = np.zeros((8, 8), np.uint8)
        bayer[::2, ::2], bayer[1::2, 1::2] = BGR[2], BGR[0]
        bayer[::2, 1::2] = bayer[1::2, ::2] = BGR[1]
        yuyv = np.full((8, 8, 2), 128, np.uint8)
        yuyv[:, :, 0] = 126
        # 12 bits stored in 16
        gray16 = np.full((8, 8), 4095, np.uint16)
        gray16[:4] = 0

        for encoding, img, expected, bigendian in (
                ("bgr8", bgr, bgr, 0),
                ("rgb8", bgr[:, :, ::-1], bgr, 0),
                ("bgra8", np.dstack([bgr, gray]), bgr, 0),
                ("rgba8", np.dstack([bgr[:, :, ::-1], gray]), bgr, 0),
                ("mono8", gray, gray, 0),
                ("bayer_rggb8", bayer, bgr, 0),
                ("bayer_grbg8", np.roll(bayer, 1, 1), bgr, 0),
                ("bayer_gbrg8", np.roll(bayer, 1, 0), bgr, 0),
                ("bayer_bggr8", np.roll(bayer, (1, 1), (0, 1)), bgr, 0),
                ("yuv422_yuy2", yuyv, np.full((8, 8, 3), 128, np.uint8), 0),
                ("yuv422", yuyv[:, :, ::-1], np.full((8, 8, 3), 128, np.uint8), 0),
                ("mono16", gray16.astype("<u2"), gray16 // 16, 0),
                ("mono16", gray16.astype(">u2"), gray16 // 16, 1)):
            with self.subTest(encoding=encoding, bigendian=bigendian):
                path = self.dir / f"{encoding}_{bigendian}"
                writer = BagWriter(path, 1)
                writer.write_raw("/left", START, img, encoding, _padding=6, _bigendian=bigendian)
                writer.bag.close()
                self.out = self.dir / f"out_{encoding}_{bigendian}"
                self.extract(1, [path], topics=("/left",))
                res = cv2.imread(str(self.out / "cam0" / f"{START}.png"), cv2.IMREAD_UNCHANGED)
                np.testing.assert_allclose(res.astype(int), expected, atol=2)

    def test_ambiguous_images(self):
        groups, nb_ambiguous = rosbag_images.group_stamps([{0, 100}, {1, 2, 101}], 5)
        self.assertEqual(groups, [{0: 100, 1: 101}])
        self.assertEqual(nb_ambiguous, 3)


if __name__ == "__main__":
    unittest.main()
