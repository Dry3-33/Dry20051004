#!/usr/bin/env python3
"""ROS 1 listener used to prove that the converted bag can be played and decoded.

Run with ROS Noetic sourced, plus the message-only overlay that provides
livox_ros_driver2/CustomMsg.  Counts every message delivered over real ROS 1
topic transport and writes a JSON snapshot to --out (also on SIGINT).
"""

import argparse
import json
import os
import threading
import time
from collections import Counter

import rospy
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage
from livox_ros_driver2.msg import CustomMsg


EXPECTED = {
    "/camera_info": 4970,
    "/image_raw": 4970,
    "/livox/imu": 38744,
    "/livox/lidar": 1937,
    "/tf_static": 2,
}


class Probe(object):
    def __init__(self, out_path, write_every=250):
        self.out_path = out_path
        self.write_every = write_every
        self.counts = Counter()
        self.rate_hz = Counter()
        self.details = {}
        self.started = time.time()
        self.first_msg_time = None
        self.last_msg_time = None
        self._lock = threading.Lock()
        rospy.init_node("bag_playback_probe", anonymous=False)

        self.subs = [
            rospy.Subscriber("/image_raw", Image, self.image_cb, queue_size=200,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/camera_info", CameraInfo, self.info_cb, queue_size=200,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/livox/imu", Imu, self.imu_cb, queue_size=1000,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/livox/lidar", CustomMsg, self.lidar_cb, queue_size=200,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/tf_static", TFMessage, self.tf_cb, queue_size=10,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
        ]
        self.write_snapshot()
        rospy.loginfo("bag_playback_probe ready")

    def _bump(self, topic):
        with self._lock:
            self.counts[topic] += 1
            now = time.time()
            if self.first_msg_time is None:
                self.first_msg_time = now
            self.last_msg_time = now
            total = sum(self.counts.values())
            if total % self.write_every == 0:
                self.write_snapshot()

    @staticmethod
    def _stamp(stamp):
        return [stamp.secs, stamp.nsecs]

    def image_cb(self, msg):
        self.details.setdefault("image", {
            "width": msg.width, "height": msg.height, "encoding": msg.encoding,
            "step": msg.step, "data_len": len(msg.data), "frame_id": msg.header.frame_id,
        })
        self.details["image"]["last_stamp"] = self._stamp(msg.header.stamp)
        self._bump("/image_raw")

    def info_cb(self, msg):
        self.details.setdefault("camera_info", {
            "width": msg.width, "height": msg.height,
            "distortion_model": msg.distortion_model,
            "K": [round(float(x), 6) for x in msg.K],
            "D": [round(float(x), 6) for x in msg.D],
            "frame_id": msg.header.frame_id,
        })
        self._bump("/camera_info")

    def imu_cb(self, msg):
        self.details.setdefault("imu", {})
        self.details["imu"].update({
            "frame_id": msg.header.frame_id,
            "last_stamp": self._stamp(msg.header.stamp),
            "linear_acceleration": [round(msg.linear_acceleration.x, 6),
                                     round(msg.linear_acceleration.y, 6),
                                     round(msg.linear_acceleration.z, 6)],
            "angular_velocity": [round(msg.angular_velocity.x, 6),
                                 round(msg.angular_velocity.y, 6),
                                 round(msg.angular_velocity.z, 6)],
        })
        self._bump("/livox/imu")

    def lidar_cb(self, msg):
        lidar = self.details.setdefault("lidar", {
            "lidar_id": msg.lidar_id, "frame_id": msg.header.frame_id,
            "timebase": msg.timebase,
            "first_point_num": msg.point_num,
            "first_points_len": len(msg.points),
            "first_point": {
                "offset_time": msg.points[0].offset_time,
                "x": round(msg.points[0].x, 6),
                "y": round(msg.points[0].y, 6),
                "z": round(msg.points[0].z, 6),
                "reflectivity": msg.points[0].reflectivity,
                "tag": msg.points[0].tag,
                "line": msg.points[0].line,
            },
        })
        lidar["last_point_num"] = msg.point_num
        lidar["last_points_len"] = len(msg.points)
        lidar["last_stamp"] = self._stamp(msg.header.stamp)
        self._bump("/livox/lidar")

    def tf_cb(self, msg):
        frames = self.details.setdefault("tf_static", [])
        for t in msg.transforms:
            frames.append([t.header.frame_id, t.child_frame_id])
        self._bump("/tf_static")

    def write_snapshot(self):
        data = {
            "node": rospy.get_name() if rospy.core.is_initialized() else "bag_playback_probe",
            "counts": dict(self.counts),
            "expected": EXPECTED,
            "complete": all(self.counts.get(k, 0) == v for k, v in EXPECTED.items()),
            "wall_started": self.started,
            "first_msg_time": self.first_msg_time,
            "last_msg_time": self.last_msg_time,
            "details": self.details,
        }
        tmp = self.out_path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f, ensure_ascii=False, indent=2, sort_keys=True)
        os.replace(tmp, self.out_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    probe = Probe(args.out)
    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    finally:
        probe.write_snapshot()
        rospy.loginfo("probe final counts: %s", dict(probe.counts))


if __name__ == "__main__":
    main()
