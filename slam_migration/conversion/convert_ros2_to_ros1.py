#!/usr/bin/env python3
"""Convert this ROS 2 Humble (sqlite3) recording to a ROS 1 Noetic .bag.

Why a custom script instead of `rosbags-convert`:
  * `/livox/lidar` is really livox_ros_driver2/msg/CustomMsg, a custom type
    which is not in rosbags' built-in ROS 2 Humble typestore.
  * The installed rosbags 0.9.23 command-line converter has no option to add
    custom types or to pick a source typestore.

Tested with Ubuntu 20.04 / Python 3.8 / rosbags 0.9.23.

Requires:
  * a source directory containing metadata.yaml and the .db3 whose topics
    table declares /livox/lidar as livox_ros_driver2/msg/CustomMsg
    (in this run: ~/slam_work/ros2_fixed, see the README in this folder);
  * msg_defs/livox_ros_driver2/CustomMsg.msg and CustomPoint.msg
    (official definitions fetched from Livox-SDK/livox_ros_driver2).
"""

import argparse
import json
import sys
import time
from collections import Counter
from pathlib import Path

from rosbags.rosbag1 import Writer as Writer1
from rosbags.rosbag2 import Reader as Reader2
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

CUSTOM_TYPES = {
    "livox_ros_driver2/msg/CustomMsg": "livox_ros_driver2/CustomMsg.msg",
    "livox_ros_driver2/msg/CustomPoint": "livox_ros_driver2/CustomPoint.msg",
}

# ROS 1 message definitions (same field layout as the official Livox msg files,
# but using ROS 1 type spelling and the ROS 1 std_msgs/Header with its `seq`).
CUSTOM_ROS1_TYPES = {
    "livox_ros_driver2/msg/CustomPoint": (
        "uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\n"
        "uint8 reflectivity\nuint8 tag\nuint8 line\n"
    ),
    "livox_ros_driver2/msg/CustomMsg": (
        "std_msgs/Header header\nuint64 timebase\nuint32 point_num\n"
        "uint8 lidar_id\nuint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points\n"
    ),
    # Not present in rosbags' ROS1_NOETIC store, but present in every normal
    # ROS Noetic installation (tf2_msgs).
    "tf2_msgs/msg/TFMessage": "geometry_msgs/TransformStamped[] transforms\n",
}


def log(message):
    print(message, flush=True)


def build_typestores(msg_dir):
    """Create a ROS 2 reader typestore and a ROS 1 writer typestore."""
    custom = {}
    for typename, filename in CUSTOM_TYPES.items():
        text = (msg_dir / filename).read_text()
        types = get_types_from_msg(text, typename)
        custom.update(types)
        log("registered custom type: %s" % typename)

    # Used to convert CDR bytes -> ROS 1 serialized message bytes.
    ros2_store = get_typestore(Stores.ROS2_HUMBLE)
    ros2_store.register(custom)

    # Used to generate ROS 1 connection headers (definition + md5sum).
    # IMPORTANT: use the native ROS 1 Noetic definitions, not the ROS 2
    # definitions with only Header swapped out.  sensor_msgs/CameraInfo differs
    # between ROS 2 and ROS 1 (ROS 1 has uppercase K/D/R/P field names); using
    # ROS 2 definitions here gives md5 b5aff... while real ROS 1 Noetic expects
    # c9a58c... and subscribers then refuse to connect to /camera_info.
    ros1_defstore = get_typestore(Stores.ROS1_NOETIC)
    for typename, text in CUSTOM_ROS1_TYPES.items():
        ros1_defstore.register(get_types_from_msg(text, typename))
    return ros2_store, ros1_defstore


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("src", type=Path, help="corrected rosbag2 directory")
    parser.add_argument("dst", type=Path, help="destination .bag file")
    parser.add_argument(
        "--msg-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "msg_defs",
        help="directory containing CustomMsg.msg / CustomPoint.msg",
    )
    parser.add_argument(
        "--max-messages",
        type=int,
        default=0,
        help="stop after N messages (smoke tests only; 0 = all)",
    )
    parser.add_argument("--progress-every", type=int, default=2000)
    args = parser.parse_args()

    if args.dst.exists():
        log("ERROR: destination already exists: %s" % args.dst)
        return 2
    if not (args.src / "metadata.yaml").exists():
        log("ERROR: metadata.yaml not found in source directory %s" % args.src)
        return 2

    ros2_store, ros1_defstore = build_typestores(args.msg_dir)
    args.dst.parent.mkdir(parents=True, exist_ok=True)

    started = time.time()
    counts = Counter()
    total = 0
    with Reader2(args.src) as reader, Writer1(str(args.dst)) as writer:
        log("source: %s" % args.src)
        log("destination: %s" % args.dst)
        log("source ros distro: %s, messages: %d" % (reader.ros_distro, reader.message_count))
        connmap = {}
        for rconn in reader.connections:
            # /tf_static has durability=1 (transient local) in the source bag.
            latching = int("durability: 1" in (rconn.ext.offered_qos_profiles or ""))
            wconn = writer.add_connection(
                rconn.topic,
                rconn.msgtype,
                typestore=ros1_defstore,
                latching=latching,
            )
            connmap[rconn.id] = wconn
            log(
                "connection %d: %s  %s  count=%d  latching=%d"
                % (rconn.id, rconn.topic, rconn.msgtype, rconn.msgcount, latching)
            )

        try:
            for rconn, timestamp, rawdata in reader.messages():
                if args.max_messages and total >= args.max_messages:
                    break
                ros1data = ros2_store.cdr_to_ros1(rawdata, rconn.msgtype)
                writer.write(connmap[rconn.id], timestamp, ros1data)
                counts[rconn.topic] += 1
                total += 1
                if args.progress_every and total % args.progress_every == 0:
                    elapsed = time.time() - started
                    log(
                        "progress: %d messages, %.1f s elapsed, %.1f msg/s"
                        % (total, elapsed, total / max(elapsed, 1e-9))
                    )
        except BaseException:
            log("FAILED after %d messages; partial bag is not usable" % total)
            raise

    elapsed = time.time() - started
    log("done: %d messages in %.1f s (%.1f msg/s)" % (total, elapsed, total / max(elapsed, 1e-9)))
    for topic in sorted(counts):
        log("  %s: %d" % (topic, counts[topic]))
    log("bag size: %.2f GB" % (args.dst.stat().st_size / 1e9))

    summary = {
        "source": str(args.src),
        "destination": str(args.dst),
        "messages": total,
        "seconds": round(elapsed, 2),
        "counts": dict(counts),
        "bag_size_bytes": args.dst.stat().st_size,
    }
    if not args.max_messages:
        (args.dst.parent / (args.dst.stem + ".conversion.json")).write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
