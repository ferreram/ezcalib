"""Common part of extract_ros1_bag.py and extract_ros2_bag.py.

EZCalib considers that images with the same file name in the folders of two cameras were taken simultaneously.
The images are thus named after the timestamp of their group: the images, at most one per camera, whose timestamps
all lie within the synchronization tolerance. An image without counterpart gets a name of its own: a frame dropped by
a camera never shifts the following ones.
"""

import argparse
import re
import signal
from contextlib import ExitStack
import sys
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
from rosbags.rosbag1 import ReaderError as Reader1Error
from rosbags.rosbag2 import ReaderError as Reader2Error

IMAGE = "sensor_msgs/msg/Image"
COMPRESSED_IMAGE = "sensor_msgs/msg/CompressedImage"

# OpenCV names the Bayer patterns after the second row, ROS after the first one
BAYER_TO_BGR = {
    "bayer_rggb": cv2.COLOR_BayerBG2BGR,
    "bayer_bggr": cv2.COLOR_BayerRG2BGR,
    "bayer_gbrg": cv2.COLOR_BayerGR2BGR,
    "bayer_grbg": cv2.COLOR_BayerGB2BGR,
}

# Encoding: (bytes per value, channels, OpenCV conversion)
ENCODINGS = {
    "mono8": (1, 1, None),
    "8UC1": (1, 1, None),
    "mono16": (2, 1, None),
    "16UC1": (2, 1, None),
    "bgr8": (1, 3, None),
    "8UC3": (1, 3, None),
    "rgb8": (1, 3, cv2.COLOR_RGB2BGR),
    "bgra8": (1, 4, cv2.COLOR_BGRA2BGR),
    "8UC4": (1, 4, cv2.COLOR_BGRA2BGR),
    "rgba8": (1, 4, cv2.COLOR_RGBA2BGR),
    "bgr16": (2, 3, None),
    "rgb16": (2, 3, cv2.COLOR_RGB2BGR),
    "yuv422": (1, 2, cv2.COLOR_YUV2BGR_UYVY),
    "uyvy": (1, 2, cv2.COLOR_YUV2BGR_UYVY),
    "yuv422_yuy2": (1, 2, cv2.COLOR_YUV2BGR_YUY2),
    "yuyv": (1, 2, cv2.COLOR_YUV2BGR_YUY2),
}
for pattern, conversion in BAYER_TO_BGR.items():
    ENCODINGS[pattern + "8"] = (1, 1, conversion)
    ENCODINGS[pattern + "16"] = (2, 1, conversion)


def warn(_msg):
    print(f"WARNING: {_msg}", file=sys.stderr)


def to_8_bits(_img):
    """Stretch the 16-bit images: most of them only use 10 or 12 bits, and would be read as almost black by EZCalib."""
    if _img.dtype == np.uint8:
        return _img
    white = max(np.percentile(_img, 99.9), 1)
    return np.clip(_img * (255. / white), 0, 255).astype(np.uint8)


def decode_image(_msg):
    """Convert an Image message to an 8-bit gray or BGR image."""
    if _msg.encoding not in ENCODINGS:
        raise NotImplementedError(f"encoding '{_msg.encoding}' is not supported (only {', '.join(ENCODINGS)})")

    nb_bytes, channels, conversion = ENCODINGS[_msg.encoding]
    # The rows might be padded
    rows = np.asarray(_msg.data, np.uint8).reshape(_msg.height, _msg.step)[:, :_msg.width * channels * nb_bytes]
    img = np.ascontiguousarray(rows)
    if nb_bytes == 2:
        img = img.view(">u2" if _msg.is_bigendian else "<u2").astype(np.uint16)
    if channels > 1:
        img = img.reshape(_msg.height, _msg.width, channels)

    img = to_8_bits(img)
    return img if conversion is None else cv2.cvtColor(img, conversion)


def decode_compressed_image(_msg):
    """Convert a CompressedImage message to an 8-bit gray or BGR image."""
    # Unchanged: the orientation of the EXIF data, if any, must not be applied
    img = cv2.imdecode(np.asarray(_msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise ValueError(f"image that can not be decoded (format: '{_msg.format}')")

    img = to_8_bits(img)
    if img.ndim == 3:
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR) if img.shape[2] == 4 else img

    # Some drivers compress the raw Bayer image
    pattern = _msg.format.split(";")[0].strip().rstrip("0123456789")
    return cv2.cvtColor(img, BAYER_TO_BGR[pattern]) if pattern in BAYER_TO_BGR else img


DECODERS = {IMAGE: decode_image, COMPRESSED_IMAGE: decode_compressed_image}


def group_stamps(_v_stamps, _tolerance):
    """Group the images taken simultaneously.

    _v_stamps: timestamps (ns) of each camera, without duplicates.
    Returns the groups, as {camera: timestamp}, and the number of images left out because their camera has
    several images within the tolerance: there is no way to know which one matches the other cameras.
    """
    v_all = sorted((stamp, cam) for cam, stamps in enumerate(_v_stamps) for stamp in stamps)
    v_groups = []
    nb_ambiguous = 0
    begin = 0
    while begin < len(v_all):
        end = begin
        while end < len(v_all) and v_all[end][0] - v_all[begin][0] <= _tolerance:
            end += 1
        group = {cam: stamp for stamp, cam in v_all[begin:end]}
        if len(group) == end - begin:
            v_groups.append(group)
        else:
            nb_ambiguous += end - begin
        begin = end
    return v_groups, nb_ambiguous


def limit_rate(_v_groups, _rate):
    """Keep about _rate images per second and per camera, preferably the ones seen by the most cameras."""
    start = min(_v_groups[0].values())
    v_bins = defaultdict(list)
    for group in _v_groups:
        v_bins[int((min(group.values()) - start) * 1e-9 * _rate)].append(group)

    v_kept = []
    for v_bin in v_bins.values():
        seen = set()
        for group in sorted(v_bin, key=len, reverse=True):
            if not seen & group.keys():
                v_kept.append(group)
                seen |= group.keys()
    return v_kept


def nearest_offsets(_stamps_a, _stamps_b):
    """Offsets (ms) between the images of the camera that has the fewest ones and the nearest images of the other."""
    few, many = sorted((np.array(sorted(_stamps_a)), np.array(sorted(_stamps_b))), key=len)
    idx = np.searchsorted(many, few)
    before = np.abs(few - many[np.maximum(idx - 1, 0)])
    after = np.abs(few - many[np.minimum(idx, len(many) - 1)])
    return np.minimum(before, after) * 1e-6


def parse_args(_description, _bag_help):
    parser = argparse.ArgumentParser(description=_description)
    parser.add_argument("bags", nargs="+", type=Path, metavar="bag", help=_bag_help)
    parser.add_argument("--topics", nargs="+", default=[], metavar="TOPIC",
                        help="image topic of each camera, cam0 first. Without it, the image topics are only listed")
    parser.add_argument("--output", type=Path, help="output folder: the images are written in its cam0, cam1... subfolders")
    parser.add_argument("--sync-tolerance", type=float, default=1., metavar="MS",
                        help="maximum time between images considered as simultaneous, in ms (default: %(default)s)")
    parser.add_argument("--rate", type=float, metavar="HZ",
                        help="number of images per second to keep for each camera (default: all of them)")
    parser.add_argument("--bag-time", action="store_true",
                        help="use the time at which the messages were recorded instead of the timestamps of their headers")
    parser.add_argument("--overwrite", action="store_true", help="delete the images of a previous extraction from the output folder")
    args = parser.parse_args()

    if args.topics and args.output is None:
        parser.error("--output is required with --topics")
    args.topics = ["/" + topic.lstrip("/") for topic in args.topics]
    if len(set(args.topics)) != len(args.topics):
        parser.error("the same topic is given several times")
    if not args.sync_tolerance >= 0:
        parser.error("--sync-tolerance can not be negative")
    if args.rate is not None and not args.rate > 0:
        parser.error("--rate must be positive")
    return args


def list_topics(_v_readers):
    counts = defaultdict(int)
    for reader in _v_readers:
        for connection in reader.connections:
            if connection.msgtype in DECODERS:
                counts[connection.topic, connection.msgtype] += connection.msgcount
    if not counts:
        return "No image topic in the bag"
    return "\n".join(["Image topics:"] + [f"  {topic}  ({msgtype}, {nb} messages)"
                                          for (topic, msgtype), nb in sorted(counts.items())])


def read_messages(_v_readers, _topics):
    """Yield the camera index, type, recording time and raw data of the messages of the given topics."""
    for reader in _v_readers:
        connections = [c for c in reader.connections if c.topic in _topics and c.msgtype in DECODERS]
        # All the topics would be read without any connection
        if connections:
            for connection, bag_stamp, raw in reader.messages(connections=connections):
                yield _topics.index(connection.topic), connection.msgtype, bag_stamp, raw


def read_stamps(_v_readers, _args, _header_stamp):
    """Read the timestamps of each camera, all from the same clock. Returns them and if they are the recording times."""
    v_header_stamps = [[] for _ in _args.topics]
    v_bag_stamps = [[] for _ in _args.topics]
    for cam, _, bag_stamp, raw in read_messages(_v_readers, _args.topics):
        v_header_stamps[cam].append(_header_stamp(raw))
        v_bag_stamps[cam].append(bag_stamp)

    for topic, stamps in zip(_args.topics, v_bag_stamps):
        if not stamps:
            raise ValueError(f"no image in the topic {topic}\n{list_topics(_v_readers)}")

    use_bag_time = _args.bag_time
    v_unset = [topic for topic, stamps in zip(_args.topics, v_header_stamps) if 0 in stamps]
    if v_unset and not use_bag_time:
        use_bag_time = True
        warn(f"no timestamp in the headers of {', '.join(v_unset)}: the recording time is used for all the cameras")
    if use_bag_time and len(_args.topics) > 1:
        warn("the recording time includes the transmission delays: the images might not be matched properly")

    v_stamps = []
    for topic, stamps in zip(_args.topics, v_bag_stamps if use_bag_time else v_header_stamps):
        v_stamps.append(set(stamps))
        if len(v_stamps[-1]) != len(stamps):
            warn(f"{topic}: {len(stamps) - len(v_stamps[-1])} images left out, with the same timestamp as another one")
    return v_stamps, use_bag_time


def match_images(_v_stamps, _args):
    """Group the images of all the cameras and report how well they are synchronized."""
    if len(_v_stamps) == 1:
        return [{0: stamp} for stamp in sorted(_v_stamps[0])]

    # Above half a period, an image could be matched with the previous or the next one of another camera
    min_period = min((np.median(np.diff(sorted(stamps))) * 1e-6 for stamps in _v_stamps if len(stamps) > 1), default=np.inf)
    if 2 * _args.sync_tolerance >= min_period:
        raise ValueError(f"--sync-tolerance must be below half the period of the cameras ({min_period / 2:.3f} ms)")

    v_groups, nb_ambiguous = group_stamps(_v_stamps, round(_args.sync_tolerance * 1e6))
    if nb_ambiguous:
        warn(f"{nb_ambiguous} images left out: several images of a camera within the synchronization tolerance")

    print(f"\nSynchronization with cam0 (tolerance: {_args.sync_tolerance:g} ms):")
    for cam in range(1, len(_v_stamps)):
        nb_common = sum(0 in group and cam in group for group in v_groups)
        nb_max = min(len(_v_stamps[0]), len(_v_stamps[cam]))
        offsets = nearest_offsets(_v_stamps[0], _v_stamps[cam])
        print(f"  cam{cam}: {nb_common} / {nb_max} images matched, offset to the nearest image: "
              f"median {np.median(offsets):.3f} ms, 95% below {np.percentile(offsets, 95):.3f} ms")
        if 2 * nb_common < nb_max:
            warn(f"most of the images of cam{cam} and cam0 are not simultaneous. Increase --sync-tolerance only if the "
                 "cameras are triggered together, or if the target was still: otherwise, the transformation between the "
                 "cameras will be wrong")
    return v_groups


def previous_images(_args):
    """List the images written by a previous extraction: they would be mixed with the new ones."""
    v_files = list(_args.output.glob("cam*/*"))
    if any(not re.fullmatch(r"\d{19,}\.png", file.name) for file in v_files):
        raise ValueError(f"the cam* folders of {_args.output} contain other files: use another folder")
    if v_files and not _args.overwrite:
        raise ValueError(f"{_args.output} already contains images: use another folder, or --overwrite to delete them")
    return v_files


def write_images(_v_readers, _args, _v_groups, _use_bag_time, _header_stamp, _deserialize):
    """Write the images of the groups. Returns the number of images written for each camera."""
    # Zero-padded, as EZCalib reads the images in alphabetical order. Always .png: the extensions must match too
    names = {(cam, stamp): f"{min(group.values()):019d}.png" for group in _v_groups for cam, stamp in group.items()}
    nb_total = len(names)
    v_nb_written = [0] * len(_args.topics)
    v_folders = [_args.output / f"cam{cam}" for cam in range(len(_args.topics))]
    for folder in v_folders:
        folder.mkdir(parents=True, exist_ok=True)

    print(f"\nWriting {nb_total} images...")
    for cam, msgtype, bag_stamp, raw in read_messages(_v_readers, _args.topics):
        # Removed once written, in case of duplicates
        name = names.pop((cam, bag_stamp if _use_bag_time else _header_stamp(raw)), None)
        if name is None:
            continue
        try:
            img = DECODERS[msgtype](_deserialize(raw, msgtype))
        except NotImplementedError as err:
            raise ValueError(f"{_args.topics[cam]}: {err}") from None
        except (ValueError, cv2.error) as err:
            warn(f"{_args.topics[cam]}: {name} left out, {err}")
            continue
        if not cv2.imwrite(str(v_folders[cam] / name), img):
            raise OSError(f"can not write {v_folders[cam] / name}")
        v_nb_written[cam] += 1
        if sum(v_nb_written) % max(nb_total // 20, 1) == 0:
            print(f"  {sum(v_nb_written)} / {nb_total}")

    print("\nImages written:")
    for cam, topic in enumerate(_args.topics):
        print(f"  cam{cam}: {v_nb_written[cam]} images from {topic}")
    print("\nFor the EZCalib config file:\n\ninput_images_folder:")
    for folder in v_folders:
        print(f"  - {folder.resolve()}/")
    return v_nb_written


def extract(_args, _reader_class, _header_stamp, _deserialize):
    with ExitStack() as stack:
        v_readers = [stack.enter_context(_reader_class(bag)) for bag in _args.bags]
        if not _args.topics:
            print(list_topics(v_readers))
            return

        previous_images(_args)  # Fail early
        v_stamps, use_bag_time = read_stamps(v_readers, _args, _header_stamp)
        v_groups = match_images(v_stamps, _args)
        if _args.rate and v_groups:
            v_groups = limit_rate(v_groups, _args.rate)
        for file in previous_images(_args):
            file.unlink()
        try:
            v_nb_written = write_images(v_readers, _args, v_groups, use_bag_time, _header_stamp, _deserialize)
        except BaseException:
            # Interrupted: an incomplete set of images could go unnoticed. The folders had no other image
            _args.overwrite = True
            for file in previous_images(_args):
                file.unlink()
            raise
        if 0 in v_nb_written:
            raise ValueError("no image written for some of the cameras")


def run(_description, _bag_help, _reader_class, _header_stamp, _deserialize):
    """Command line program.

    _reader_class: reader of the rosbags package
    _header_stamp: function that reads the timestamp (ns) of a serialized message
    _deserialize: function that converts a serialized message, given its type
    """
    args = parse_args(_description, _bag_help)
    # Stop as with Ctrl+C, to clean up
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        extract(args, _reader_class, _header_stamp, _deserialize)
    except (OSError, ValueError, Reader1Error, Reader2Error) as err:
        sys.exit(f"ERROR: {err}")
    except KeyboardInterrupt:
        sys.exit("\nInterrupted")
