#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "numpy",
#   "opencv-python-headless",
#   "rosbags>=0.11,<0.12",
# ]
# ///
"""Extract the images of ROS2 bags (sqlite3 or mcap) into one folder per camera, as expected by EZCalib."""

import struct

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

from rosbag_images import run


def header_stamp(_raw):
    """Timestamp (ns) of a serialized message that starts with a header (sec, nanosec)."""
    # The second byte of the CDR encapsulation gives the endianness
    sec, nsec = struct.unpack_from("<iI" if _raw[1] & 1 else ">iI", _raw, 4)
    return sec * 10**9 + nsec


if __name__ == "__main__":
    # The image messages are the same in all the ROS2 distributions
    run(__doc__, "ROS2 bag: folder with a metadata.yaml, or a single .db3 / .mcap file", Reader, header_stamp,
        get_typestore(Stores.ROS2_HUMBLE).deserialize_cdr)
