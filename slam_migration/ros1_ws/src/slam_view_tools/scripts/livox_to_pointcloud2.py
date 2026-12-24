#!/usr/bin/env python3
"""Relay livox_ros_driver2/CustomMsg -> sensor_msgs/PointCloud2 for RViz.

Only for viewing the converted bag: it does not modify the bag and does not
change any other topic.  Output topic: /livox/lidar_cloud.

Point layout (24 bytes, little endian):
  0  float32 x
  4  float32 y
  8  float32 z
 12  float32 intensity   (Livox reflectivity, 0..255)
 16  uint8   tag
 17  uint8   line
 20  uint32  offset_time (nanoseconds relative to timebase)

The all-zero / non-finite "no return" points are dropped for display.
"""

import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from livox_ros_driver2.msg import CustomMsg


class LivoxToPointCloud2(object):
    def __init__(self):
        self.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="tag", offset=16, datatype=PointField.UINT8, count=1),
            PointField(name="line", offset=17, datatype=PointField.UINT8, count=1),
            PointField(name="offset_time", offset=20, datatype=PointField.UINT32, count=1),
        ]
        self.dtype = np.dtype({
            "names": ["x", "y", "z", "intensity", "tag", "line", "offset_time"],
            "formats": ["<f4", "<f4", "<f4", "<f4", "u1", "u1", "<u4"],
            "offsets": [0, 4, 8, 12, 16, 17, 20],
            "itemsize": 24,
        })
        self.pub = rospy.Publisher("/livox/lidar_cloud", PointCloud2, queue_size=10)
        self.sub = rospy.Subscriber("/livox/lidar", CustomMsg, self.callback, queue_size=10)
        self.seq = 0
        self.input_frames = 0
        self.output_points = 0
        rospy.loginfo("livox_to_pointcloud2 ready: /livox/lidar (CustomMsg) -> /livox/lidar_cloud (PointCloud2)")

    def callback(self, msg):
        n = len(msg.points)
        if n == 0:
            return
        pts = msg.points
        payload = np.zeros(n, dtype=self.dtype)
        payload["x"] = np.fromiter((p.x for p in pts), dtype="<f4", count=n)
        payload["y"] = np.fromiter((p.y for p in pts), dtype="<f4", count=n)
        payload["z"] = np.fromiter((p.z for p in pts), dtype="<f4", count=n)
        payload["intensity"] = np.fromiter((p.reflectivity for p in pts), dtype="<f4", count=n)
        payload["tag"] = np.fromiter((p.tag for p in pts), dtype="u1", count=n)
        payload["line"] = np.fromiter((p.line for p in pts), dtype="u1", count=n)
        payload["offset_time"] = np.fromiter((p.offset_time for p in pts), dtype="<u4", count=n)

        # Livox uses (0,0,0) for invalid / no-return points; drop them for a
        # clean display.  Keep everything else untouched.
        x, y, z = payload["x"], payload["y"], payload["z"]
        valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & ((x != 0) | (y != 0) | (z != 0))
        payload = payload[valid]
        count = int(payload.shape[0])
        if count == 0:
            return

        out = PointCloud2()
        self.seq += 1
        out.header.seq = self.seq
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id or "livox_frame"
        out.height = 1
        out.width = count
        out.fields = self.fields
        out.is_bigendian = False
        out.point_step = 24
        out.row_step = 24 * count
        out.data = payload.tobytes()
        out.is_dense = True
        self.pub.publish(out)

        self.input_frames += 1
        self.output_points += count
        if self.input_frames % 100 == 0:
            rospy.loginfo("livox_to_pointcloud2: %d frames -> PointCloud2 (%d points last frame)",
                          self.input_frames, count)


def main():
    rospy.init_node("livox_to_pointcloud2", anonymous=False)
    LivoxToPointCloud2()
    rospy.spin()


if __name__ == "__main__":
    main()
