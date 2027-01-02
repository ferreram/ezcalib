#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "numpy",
#   "opencv-python-headless",
#   "rosbags>=0.11,<0.12",
# ]
# ///
"""Write the bags of test_gui_ros_bags in a folder: a ROS1 one and a ROS2 one with two cameras, and a longer ROS1 one."""

import sys
from pathlib import Path

import numpy as np

from test_rosbag_scripts import MS, PERIOD, START, BagWriter, color_image

folder = Path(sys.argv[1])
for name, ros in (("stereo.bag", 1), ("stereo_ros2", 2)):
    writer = BagWriter(folder / name, ros)
    for i in range(20):
        # The right camera is listed after the left one, and 2 ms late
        writer.write_raw("/left", START + i * PERIOD, color_image(10 * i))
        writer.write_compressed("/right/compressed", START + i * PERIOD + 2 * MS, color_image(10 * i))
    writer.bag.close()

writer = BagWriter(folder / "long.bag", 1)
img = np.random.default_rng(0).integers(0, 255, (1500, 2000, 3), np.uint8)
for i in range(60):
    writer.write_raw("/left", START + i * PERIOD, img)
writer.bag.close()
