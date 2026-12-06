#!/usr/bin/env python3

from __future__ import annotations

import json
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

try:
    import rospy
    import tf2_ros
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
except ImportError as exc: # pragma: no cover - ROS
    sys.stderr.write(
        " ROS 1 (%s).\n"
        " /ROS Noetic:\n"
        "    source /opt/ros/noetic/setup.bash\n"
        " ROS :\n"
        "    python3 -m insulator_vision.cli <image>\n" % exc
    )
    raise SystemExit(2)

from .detector import DetectorConfig, InsulatorDetector
from .geometry import estimate_pylon_position, quat_to_matrix
from .io_utils import imwrite_unicode
from .registry import PylonRegistry
from .pylon import group_pylons
from .viz import draw_detections

class InsulatorInspector:
    def __init__(self) -> None:
        self.image_topic = rospy.get_param("~image_topic", "/front_camera/image_raw")
        self.info_topic = rospy.get_param("~camera_info_topic", "/front_camera/camera_info")
        self.output_topic = rospy.get_param("~output_topic", "/insulators")
        self.map_frame = rospy.get_param("~map_frame", "aruco_map")
        self.min_conf = float(rospy.get_param("~min_confidence", 0.35))
        self.publish_period = float(rospy.get_param("~publish_period", 0.5))
        self.publish_image = bool(rospy.get_param("~publish_image", False))
        self.image_output_dir = str(rospy.get_param("~image_output_dir", ""))
        self.use_typed = bool(rospy.get_param("~use_typed_msg", False))
        self.typed_topic = rospy.get_param("~typed_topic", "/insulators_typed")

        self.detector = InsulatorDetector(DetectorConfig())
        self.registry = PylonRegistry()
        self.bridge = CvBridge()
        self.K: Optional[np.ndarray] = None
        self.camera_frame: Optional[str] = None
        self._last_publish = 0.0
        self._last_report = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.pub = rospy.Publisher(self.output_topic, String, queue_size=10)
        self.pub_image = (rospy.Publisher(self.output_topic + "/image", Image, queue_size=2)
                          if self.publish_image else None)

        self.typed_pub = None
        self._Insulator = None
        if self.use_typed:
            try:
                from insulator_msgs.msg import Insulator, InsulatorArray
                self._Insulator = Insulator
                self.typed_pub = rospy.Publisher(self.typed_topic, InsulatorArray, queue_size=10)
            except ImportError:
                rospy.logwarn("insulator_msgs — JSON")

        rospy.Subscriber(self.info_topic, CameraInfo, self.on_info, queue_size=5)
        rospy.Subscriber(self.image_topic, Image, self.on_image, queue_size=1,
                         buff_size=2 ** 24)
        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo("insulator_inspector: %s -> %s (map=%s)",
                      self.image_topic, self.output_topic, self.map_frame)

    # ------------------------------------------------------------------
    def _publish_typed(self, snap: Dict) -> None:
        if self.typed_pub is None or self._Insulator is None:
            return
        from insulator_msgs.msg import InsulatorArray
        arr = InsulatorArray()
        arr.header.stamp = rospy.Time.from_sec(snap["stamp"])
        arr.header.frame_id = snap["frame_id"]
        for r in snap["insulators"]:
            m = self._Insulator()
            m.pylon_id = r["pylon_id"]
            m.x = float(r["x"]) if r["x"] is not None else float("nan")
            m.y = float(r["y"]) if r["y"] is not None else float("nan")
            m.number = int(r["number"])
            m.color = r["color"]
            m.status = r["status"]
            m.confidence = float(r["confidence"])
            m.stamp = rospy.Time.from_sec(float(r.get("stamp", snap["stamp"])))
            arr.insulators.append(m)
        self.typed_pub.publish(arr)

    def on_info(self, msg: CameraInfo) -> None:
        self.K = np.array(msg.K, dtype=float).reshape(3, 3)
        if msg.header.frame_id:
            self.camera_frame = msg.header.frame_id

    def _camera_pose(self, stamp) -> Optional[Tuple[Tuple[float, float, float], np.ndarray]]:
        if not self.camera_frame:
            return None
        try:
            tr = self.tf_buffer.lookup_transform(self.map_frame, self.camera_frame,
                                                 rospy.Time(0), rospy.Duration(0.2))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None
        t = tr.transform.translation
        q = tr.transform.rotation
        return (t.x, t.y, t.z), quat_to_matrix(q.x, q.y, q.z, q.w)

    def on_shutdown(self) -> None:
        rospy.loginfo("insulator_inspector: , : %d",
                      sum(len(i["insulators"]) for i in self.registry._items))

    # ------------------------------------------------------------------
    def on_image(self, msg: Image) -> None:
        if self.K is None or rospy.is_shutdown():
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # pragma: no cover
            rospy.logwarn_throttle(5.0, "cv_bridge: %s", exc)
            return

        dets = [d for d in self.detector.detect(frame) if d.confidence >= self.min_conf]
        if not dets:
            return

        pylons = group_pylons(dets, frame, pylon_prefix="obs")
        pose = self._camera_pose(msg.header.stamp)
        stamp = time.time()

        for pylon in pylons:
            position = None
            if pose is not None:
                position = estimate_pylon_position(pylon, self.K, pose[0], pose[1])
            self.registry.update(pylon, position, stamp)

        if stamp - self._last_publish >= self.publish_period:
            self._last_publish = stamp
            snap = self.registry.snapshot(stamp, self.map_frame)
            out = String()
            out.data = json.dumps(snap, ensure_ascii=False)
            self.pub.publish(out)
            self._publish_typed(snap)

            if stamp - self._last_report > 5.0:
                self._last_report = stamp
                rospy.loginfo(" : %d, : %d",
                              snap["count"], len(snap["pylons"]))

            if self.image_output_dir:
                annotated = draw_detections(frame, pylons)
                path = "%s/frame_%d.png" % (self.image_output_dir, int(stamp * 1000))
                imwrite_unicode(path, annotated)

        if self.pub_image is not None:
            annotated = draw_detections(frame, pylons)
            self.pub_image.publish(self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8"))

def main() -> int:
    rospy.init_node("insulator_inspector")
    InsulatorInspector()
    try:
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    return 0

if __name__ == "__main__":
    sys.exit(main())
