#!/usr/bin/env python3
"""YOLOv11 2D object detection overlay for the converted bag's /image_raw.

Subscribes : /image_raw                (sensor_msgs/Image, rgb8 from the bag)
Publishes  : /slam_view_tools/detected_image  (sensor_msgs/Image, bgr8, red boxes)

This is a 2D RGB-only visualisation (same YOLOv11n weights as LV-DOT).  It
does NOT run LV-DOT's 3D dynamic obstacle detector (that one needs depth
images and robot pose, which this recording does not contain).
"""

import os
import threading
import time

import cv2
import numpy as np
import rospy
import torch
from sensor_msgs.msg import Image
from ultralytics import YOLO

# COCO classes that are relevant for this indoor office recording.  Using all
# 80 classes also gives occasional nonsense labels (e.g. a chair as "dog") at
# 640x360, so the default is limited to furniture / electronics / people.
DEFAULT_CLASS_NAMES = [
    "person", "chair", "couch", "tv", "laptop", "mouse", "keyboard",
    "cell phone", "book", "cup", "bottle", "backpack", "handbag", "suitcase",
    "dining table",
]


class YoloOverlay(object):
    def __init__(self):
        here = os.path.dirname(os.path.abspath(__file__))
        default_model = os.path.normpath(os.path.join(here, "..", "models", "yolo11n.pt"))
        self.model_path = rospy.get_param("~model", default_model)
        self.conf = float(rospy.get_param("~conf", 0.30))
        self.imgsz = int(rospy.get_param("~imgsz", 352))
        self.rate_hz = float(rospy.get_param("~rate", 10.0))
        self.torch_threads = int(rospy.get_param("~torch_threads", 4))

        # Optional class filter: comma separated COCO names (empty param -> all
        # classes).  Omitted param -> the indoor-relevant DEFAULT_CLASS_NAMES.
        cls_param = rospy.get_param("~classes", None)
        torch.set_num_threads(max(1, self.torch_threads))
        self.model = YOLO(self.model_path)
        names = self.model.names  # {class_id: class_name}
        if cls_param is None:
            wanted = set(DEFAULT_CLASS_NAMES)
            self.class_ids = [i for i, n in names.items() if n in wanted]
        elif str(cls_param).strip() == "":
            self.class_ids = None
        else:
            wanted = set(x.strip() for x in str(cls_param).split(",") if x.strip())
            self.class_ids = [i for i, n in names.items() if n in wanted]
        self.names = names

        self.lock = threading.Lock()
        self.latest = None  # (sequence, bgr image, header stamp, frame_id)
        self.sequence = 0
        self.published = 0
        self.total_boxes = 0
        self.inference_ms = 0.0

        self.pub = rospy.Publisher("/slam_view_tools/detected_image", Image, queue_size=5)
        self.sub = rospy.Subscriber("/image_raw", Image, self.on_image, queue_size=5,
                                    buff_size=4 * 1024 * 1024, tcp_nodelay=True)
        rospy.loginfo("yolo_overlay ready: model=%s imgsz=%d conf=%.2f rate=%.1fHz threads=%d classes=%s",
                      self.model_path, self.imgsz, self.conf, self.rate_hz, self.torch_threads,
                      "all" if self.class_ids is None else [names[i] for i in self.class_ids])

    def on_image(self, msg):
        try:
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.encoding == "rgb8":
                bgr = buf.reshape(msg.height, msg.width, 3)[:, :, ::-1].copy()
            elif msg.encoding == "bgr8":
                bgr = buf.reshape(msg.height, msg.width, 3).copy()
            else:
                rospy.logerr_throttle(5.0, "yolo_overlay: unsupported encoding %s" % msg.encoding)
                return
        except Exception as exc:  # noqa: BLE001
            rospy.logerr_throttle(5.0, "yolo_overlay: bad image: %r" % (exc,))
            return
        with self.lock:
            seq = self.sequence
            self.sequence += 1
            self.latest = (seq, bgr, msg.header.stamp, msg.header.frame_id)

    def _publish(self, bgr, stamp, frame_id):
        out = Image()
        out.header.stamp = stamp
        out.header.frame_id = frame_id
        h, w = bgr.shape[:2]
        out.height = h
        out.width = w
        out.step = w * 3
        out.encoding = "bgr8"
        out.is_bigendian = 0
        out.data = np.ascontiguousarray(bgr).tobytes()
        self.pub.publish(out)

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        last_seq = -1
        while not rospy.is_shutdown():
            with self.lock:
                latest = self.latest
            if latest is None or latest[0] == last_seq:
                rate.sleep()
                continue
            seq, bgr, stamp, frame_id = latest
            last_seq = seq
            t0 = time.time()
            try:
                result = self.model.predict(
                    bgr, imgsz=self.imgsz, conf=self.conf, classes=self.class_ids,
                    verbose=False,
                )[0]
            except Exception as exc:  # noqa: BLE001
                rospy.logerr_throttle(2.0, "yolo_overlay inference error: %r" % (exc,))
                rate.sleep()
                continue
            self.inference_ms = (time.time() - t0) * 1000.0
            annotated = bgr.copy()
            boxes = result.boxes
            n = 0
            if boxes is not None:
                xyxy = boxes.xyxy.cpu().numpy()
                confs = boxes.conf.cpu().numpy()
                clss = boxes.cls.cpu().numpy()
                for coords, confidence, cls_id in zip(xyxy, confs, clss):
                    x1, y1, x2, y2 = [int(round(float(v))) for v in coords]
                    x1 = max(0, min(x1, annotated.shape[1] - 1))
                    y1 = max(0, min(y1, annotated.shape[0] - 1))
                    x2 = max(0, min(x2, annotated.shape[1] - 1))
                    y2 = max(0, min(y2, annotated.shape[0] - 1))
                    # Red box (OpenCV uses BGR): clearly visible on the RGB feed.
                    cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 0, 255), 2, cv2.LINE_AA)
                    label = "%s %.2f" % (self.names[int(cls_id)], float(confidence))
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    scale, thick = 0.48, 1
                    (tw, th), baseline = cv2.getTextSize(label, font, scale, thick)
                    ty = max(th + 4, y1 - 3)
                    cv2.rectangle(annotated, (x1, ty - th - 4), (min(x1 + tw + 4, annotated.shape[1] - 1), ty + baseline - 1),
                                  (0, 0, 255), -1)
                    cv2.putText(annotated, label, (x1 + 2, ty - 2), font, scale,
                                (255, 255, 255), thick, cv2.LINE_AA)
                    n += 1
            self._publish(annotated, stamp, frame_id)
            self.published += 1
            self.total_boxes += n
            if self.published == 1 or self.published % 50 == 0:
                rospy.loginfo("yolo_overlay: frames=%d boxes_last=%d inference=%.0fms (source seq=%d)",
                              self.published, n, self.inference_ms, seq)
            rate.sleep()


def main():
    rospy.init_node("slam_view_yolo_overlay")
    overlay = YoloOverlay()
    overlay.run()


if __name__ == "__main__":
    main()
