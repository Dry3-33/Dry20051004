#!/usr/bin/env python3
"""Verify the ROS 2 Humble -> ROS 1 Noetic bag conversion.

Checks
  1. rosbag2 and rosbag1 have the same per-topic counts and the same message
     timestamps (every single message, in order).
  2. Five sample messages per topic decode on both sides and their semantic
     contents match (images byte-for-byte, lidar points field-for-field ...).

Run on the Ubuntu 20.04 machine with the same rosbags package used to convert.
"""

import argparse
import hashlib
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader as Reader1
from rosbags.rosbag2 import Reader as Reader2
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

CUSTOM_ROS2 = {
    "livox_ros_driver2/msg/CustomMsg": "livox_ros_driver2/CustomMsg.msg",
    "livox_ros_driver2/msg/CustomPoint": "livox_ros_driver2/CustomPoint.msg",
}

CUSTOM_ROS1 = {
    "livox_ros_driver2/msg/CustomPoint": (
        "uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\n"
        "uint8 reflectivity\nuint8 tag\nuint8 line\n"
    ),
    "livox_ros_driver2/msg/CustomMsg": (
        "std_msgs/Header header\nuint64 timebase\nuint32 point_num\n"
        "uint8 lidar_id\nuint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points\n"
    ),
    # rosbags' ROS1_NOETIC store does not ship tf2_msgs; add the one definition
    # that is needed here and that already exists in a normal ROS Noetic setup.
    "tf2_msgs/msg/TFMessage": "geometry_msgs/TransformStamped[] transforms\n",
}


def build_stores(msg_dir):
    ros2_store = get_typestore(Stores.ROS2_HUMBLE)
    for typename, relpath in CUSTOM_ROS2.items():
        ros2_store.register(get_types_from_msg((msg_dir / relpath).read_text(), typename))

    ros1_store = get_typestore(Stores.ROS1_NOETIC)
    for typename, text in CUSTOM_ROS1.items():
        ros1_store.register(get_types_from_msg(text, typename))
    return ros2_store, ros1_store


def raw_bytes(data):
    return data.tobytes() if hasattr(data, "tobytes") else bytes(data)


def head_tuple(msg):
    h = msg.header
    return (h.stamp.sec, h.stamp.nanosec, h.frame_id)


def close(a, b):
    return np.array_equal(np.asarray(a), np.asarray(b))


def compare_message(topic, s, d):
    """Raise AssertionError with a useful message if the two messages differ."""
    if topic != "/tf_static":  # TFMessage has per-transform headers, no top-level header
        assert head_tuple(s) == head_tuple(d), (topic, "header differs", head_tuple(s), head_tuple(d))
    if topic == "/image_raw":
        for field in ("height", "width", "encoding", "is_bigendian", "step"):
            assert getattr(s, field) == getattr(d, field), (topic, field)
        assert raw_bytes(s.data) == raw_bytes(d.data), (topic, "pixel data differs")
        return "image %dx%d %s, %d bytes, sha256=%s" % (
            d.height, d.width, d.encoding, len(d.data),
            hashlib.sha256(raw_bytes(d.data)).hexdigest()[:16],
        )
    if topic == "/camera_info":
        for field in ("width", "height", "distortion_model", "binning_x", "binning_y"):
            assert getattr(s, field) == getattr(d, field), (topic, field)
        # rosbags' ROS1 dataclass uses ROS1 capitalised D/K/R/P.
        for src_field, dst_field in (("d", "D"), ("k", "K"), ("r", "R"), ("p", "P")):
            assert close(getattr(s, src_field), getattr(d, dst_field)), (topic, src_field)
        for field in ("x_offset", "y_offset", "height", "width", "do_rectify"):
            assert getattr(s.roi, field) == getattr(d.roi, field), (topic, "roi", field)
        return "CameraInfo K=%s D=%s" % (
            np.asarray(d.K).round(3).tolist(), np.asarray(d.D).round(4).tolist()
        )
    if topic == "/livox/imu":
        for field in ("orientation", "angular_velocity", "linear_acceleration"):
            for sub in ("x", "y", "z", "w") if field == "orientation" else ("x", "y", "z"):
                assert getattr(getattr(s, field), sub) == getattr(getattr(d, field), sub), (topic, field, sub)
        for field in (
            "orientation_covariance", "angular_velocity_covariance", "linear_acceleration_covariance"
        ):
            assert close(getattr(s, field), getattr(d, field)), (topic, field)
        return "Imu acc=%s gyro=%s" % (
            [round(getattr(d.linear_acceleration, k), 4) for k in "xyz"],
            [round(getattr(d.angular_velocity, k), 4) for k in "xyz"],
        )
    if topic == "/tf_static":
        assert len(s.transforms) == len(d.transforms), (topic, "transform count")
        for st, dt in zip(s.transforms, d.transforms):
            assert head_tuple(st) == head_tuple(dt), (topic, "transform header differs")
            assert st.header.frame_id == dt.header.frame_id
            assert st.child_frame_id == dt.child_frame_id
            for sub in ("x", "y", "z"):
                assert getattr(st.transform.translation, sub) == getattr(dt.transform.translation, sub)
                assert getattr(st.transform.rotation, sub) == getattr(dt.transform.rotation, sub)
            assert st.transform.rotation.w == dt.transform.rotation.w
        parts = ["%s->%s" % (t.header.frame_id, t.child_frame_id) for t in d.transforms]
        return "TF: " + ", ".join(parts)
    if topic == "/livox/lidar":
        for field in ("timebase", "point_num", "lidar_id"):
            assert getattr(s, field) == getattr(d, field), (topic, field)
        assert list(s.rsvd) == list(d.rsvd) == [0, 0, 0]
        assert s.point_num == len(s.points) == len(d.points), (topic, "point count")
        for field in ("offset_time", "x", "y", "z", "reflectivity", "tag", "line"):
            sv = [getattr(p, field) for p in s.points]
            dv = [getattr(p, field) for p in d.points]
            assert sv == dv, (topic, "points field differs", field)
        p0 = d.points[0]
        return (
            "CustomMsg lidar_id=%d points=%d timebase=%d pt0=(x=%.4f,y=%.4f,z=%.4f,"
            "refl=%d,tag=%d,line=%d)"
            % (d.lidar_id, len(d.points), d.timebase, p0.x, p0.y, p0.z,
               p0.reflectivity, p0.tag, p0.line)
        )
    raise AssertionError("unexpected topic: " + topic)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src", type=Path, help="corrected rosbag2 directory")
    ap.add_argument("dst", type=Path, help="converted ROS 1 .bag")
    ap.add_argument("--sample-per-topic", type=int, default=5)
    ap.add_argument("--report", type=Path, default=None)
    args = ap.parse_args()
    msg_dir = Path(__file__).resolve().parent / "msg_defs"
    ros2_store, ros1_store = build_stores(msg_dir)

    # ---------- pass: counts and timestamps ----------
    events2, sizes2 = [], defaultdict(list)
    counts2 = Counter()
    with Reader2(args.src) as r:
        ros2_types = {c.topic: c.msgtype for c in r.connections}
        for conn, ts, raw in r.messages():
            events2.append((conn.topic, ts))
            sizes2[conn.topic].append(len(raw))
            counts2[conn.topic] += 1

    events1, sizes1 = [], defaultdict(list)
    counts1 = Counter()
    with Reader1(args.dst) as r:
        ros1_types = {c.topic: c.msgtype for c in r.connections}
        latch = {c.topic: getattr(c.ext, "latching", None) for c in r.connections}
        digests = {c.topic: c.digest for c in r.connections}
        for conn, ts, raw in r.messages():
            events1.append((conn.topic, ts))
            sizes1[conn.topic].append(len(raw))
            counts1[conn.topic] += 1

    errors = []
    if events1 != events2:
        # Find first divergence for a concise message.
        for i, (a, b) in enumerate(zip(events2, events1)):
            if a != b:
                errors.append("timestamp/order mismatch at message %d: src=%r dst=%r" % (i, a, b))
                break
        else:
            errors.append("message count differs: src=%d dst=%d" % (len(events2), len(events1)))
    if dict(counts2) != dict(counts1):
        errors.append("counts differ: src=%r dst=%r" % (dict(counts2), dict(counts1)))
    if ros1_types != ros2_types:
        errors.append("message types differ: src=%r dst=%r" % (ros2_types, ros1_types))
    if latch.get("/tf_static") != 1:
        errors.append("/tf_static is not marked latching in the ROS1 bag")
    # md5sums in the bag must match what real ROS 1 Noetic message classes use.
    # (ROStopic connections are rejected if this is wrong, even if bytes are OK.)
    expected_digests = {
        topic: ros1_store.generate_msgdef(msgtype)[1]
        for topic, msgtype in ros1_types.items()
    }
    for topic in sorted(ros1_types):
        if digests.get(topic) != expected_digests[topic]:
            errors.append(
                "md5 mismatch for %s: bag=%s expected_ros1=%s"
                % (topic, digests.get(topic), expected_digests[topic])
            )
    if not errors:
        print("[PASS] all %d messages: identical timestamps/order and per-topic counts" % len(events2))
        print("[PASS] ROS1 types: %s" % ros1_types)
        print("[PASS] latching flags: %r" % latch)
        print("[PASS] ROS1 message md5sums: %r" % expected_digests)

    # ---------- semantic sample comparison ----------
    n_samples = args.sample_per_topic
    chosen = {}
    for topic, n in counts2.items():
        if n <= n_samples:
            idx = list(range(n))
        else:
            idx = sorted(set(int(round(i * (n - 1) / (n_samples - 1))) for i in range(n_samples)))
        chosen[topic] = set(idx)
    src_samples = defaultdict(dict)
    with Reader2(args.src) as r:
        idx = Counter()
        for conn, ts, raw in r.messages():
            i = idx[conn.topic]
            if i in chosen[conn.topic]:
                src_samples[conn.topic][i] = (ts, raw, conn.msgtype)
            idx[conn.topic] += 1
    dst_samples = defaultdict(dict)
    with Reader1(args.dst) as r:
        idx = Counter()
        for conn, ts, raw in r.messages():
            i = idx[conn.topic]
            if i in chosen[conn.topic]:
                dst_samples[conn.topic][i] = (ts, raw, conn.msgtype)
            idx[conn.topic] += 1

    report_lines = []
    sample_checks = 0
    for topic in sorted(chosen):
        for i in sorted(chosen[topic]):
            sts, sraw, smtype = src_samples[topic][i]
            dts, draw, dmtype = dst_samples[topic][i]
            assert sts == dts
            sm = ros2_store.deserialize_cdr(sraw, smtype)
            dm = ros1_store.deserialize_ros1(draw, dmtype)
            try:
                info = compare_message(topic, sm, dm)
            except AssertionError as exc:
                errors.append("sample %s[%d] differs: %r" % (topic, i, exc))
                continue
            sample_checks += 1
            line = "[PASS] %s message #%d (ts=%d): %s" % (topic, i, dts, info)
            report_lines.append(line)
            print(line)
    if not errors:
        print("[PASS] %d sampled messages decoded on both sides and matched semantically" % sample_checks)

    summary = []
    summary.append("Verification of ROS2 -> ROS1 conversion")
    summary.append("source (rosbag2): %s" % args.src)
    summary.append("destination (rosbag1): %s" % args.dst)
    summary.append("")
    for topic in sorted(counts2):
        summary.append(
            "%-14s %6d msgs  src_bytes_total=%d  dst_bytes_total=%d"
            % (topic, counts2[topic], sum(sizes2[topic]), sum(sizes1[topic]))
        )
    summary.append("")
    summary.append("ordered timestamps identical: %s" % (events1 == events2))
    summary.append("ROS1 md5sums: " + ", ".join(
        "%s=%s" % (topic, digests.get(topic)) for topic in sorted(digests)
    ))
    summary.append("sample comparisons passed: %d / %d" % (sample_checks, sum(len(v) for v in chosen.values())))
    summary.append("errors: %d" % len(errors))
    summary.extend(errors)
    summary.append("")
    summary.append("Note: ROS2 Header has no seq; ROS1 Header.seq is set to 0 for every message")
    summary.append("(same behaviour as the upstream rosbags converter).")
    text = "\n".join(summary + [""] + report_lines) + "\n"
    if args.report:
        args.report.write_text(text)
    print()
    print("\n".join(summary))
    return 0 if not errors else 1


if __name__ == "__main__":
    sys.exit(main())
