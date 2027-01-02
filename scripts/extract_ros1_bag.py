#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "numpy",
#   "opencv-python-headless",
#   "rosbags>=0.11,<0.12",
# ]
# ///
"""Extract the images of ROS1 bags (.bag) into one folder per camera, as expected by EZCalib."""

import struct

from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

from rosbag_images import run


def header_stamp(_raw):
    """Timestamp (ns) of a serialized message that starts with a header (seq, secs, nsecs)."""
    _, sec, nsec = struct.unpack_from("<III", _raw)
    return sec * 10**9 + nsec


if __name__ == "__main__":
    run(__doc__, "ROS1 bag (several ones for a split recording)", Reader, header_stamp,
        get_typestore(Stores.ROS1_NOETIC).deserialize_ros1)
