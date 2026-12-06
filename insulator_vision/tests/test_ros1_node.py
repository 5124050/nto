
from __future__ import annotations

import json
import os
import sys
import types
from typing import Any, Dict, List

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from tools.make_test_scene import render_pylon_scene  # noqa: E402

# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
class _Time:
    def __init__(self, secs: float = 0.0) -> None:
        self.secs = secs

    @classmethod
    def from_sec(cls, secs: float) -> "_Time":
        return cls(secs)

    def to_sec(self) -> float:
        return self.secs

class _Publisher:
    def __init__(self, topic: str, msg_type: Any, queue_size: int = 10) -> None:
        self.topic = topic
        self.msg_type = msg_type
        self.published: List[Any] = []

    def publish(self, msg: Any) -> None:
        self.published.append(msg)

class _Subscriber:
    def __init__(self, topic: str, msg_type: Any, callback: Any,
                 queue_size: int = 1, buff_size: int = 0) -> None:
        self.topic = topic
        self.callback = callback

class _Header:
    def __init__(self, frame_id: str = "", stamp: float = 0.0) -> None:
        self.frame_id = frame_id
        self.stamp = _Time(stamp)

class _CameraInfo:
    def __init__(self, k: List[float], frame_id: str) -> None:
        self.K = k
        self.header = _Header(frame_id)

class _Image:
    def __init__(self, frame: np.ndarray, frame_id: str = "", stamp: float = 0.0) -> None:
        self._frame = frame
        self.header = _Header(frame_id, stamp)

class _String:
    def __init__(self, data: str = "") -> None:
        self.data = data

class _Bridge:
    def imgmsg_to_cv2(self, msg: _Image, desired_encoding: str = "bgr8") -> np.ndarray:
        return msg._frame

    def cv2_to_imgmsg(self, img: np.ndarray, encoding: str = "bgr8") -> _Image:
        return _Image(img)

class _Buffer:
    def lookup_transform(self, *args: Any, **kwargs: Any) -> Any:
        raise _LookupException(" TF")

class _LookupException(Exception):
    pass

def install_stubs() -> Dict[str, Any]:
    rospy = types.ModuleType("rospy")
    params = {
        "~image_topic": "/front_camera/image_raw",
        "~camera_info_topic": "/front_camera/camera_info",
        "~output_topic": "/insulators",
        "~map_frame": "aruco_map",
        "~min_confidence": 0.3,
        "~publish_period": 0.0,
        "~publish_image": False,
        "~image_output_dir": "",
        "~use_typed_msg": False,
    }
    rospy.get_param = lambda name, default=None: params.get(name, default)
    rospy.loginfo = lambda *a, **k: None
    rospy.logwarn = lambda *a, **k: None
    rospy.logwarn_throttle = lambda *a, **k: None
    rospy.Publisher = _Publisher
    rospy.Subscriber = _Subscriber
    rospy.Time = _Time
    rospy.Duration = lambda secs: secs
    rospy.init_node = lambda *a, **k: None
    rospy.spin = lambda: None
    rospy.is_shutdown = lambda: False
    rospy.on_shutdown = lambda cb: None
    rospy.ROSInterruptException = RuntimeError

    tf2_ros = types.ModuleType("tf2_ros")
    tf2_ros.Buffer = _Buffer
    tf2_ros.TransformListener = lambda buf: None
    tf2_ros.LookupException = _LookupException
    tf2_ros.ConnectivityException = _LookupException
    tf2_ros.ExtrapolationException = _LookupException

    cv_bridge = types.ModuleType("cv_bridge")
    cv_bridge.CvBridge = _Bridge

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.CameraInfo = _CameraInfo
    sensor_msgs_msg.Image = _Image
    sensor_msgs.msg = sensor_msgs_msg

    std_msgs = types.ModuleType("std_msgs")
    std_msgs_msg = types.ModuleType("std_msgs.msg")
    std_msgs_msg.String = _String
    std_msgs.msg = std_msgs_msg

    for name, mod in {
        "rospy": rospy,
        "tf2_ros": tf2_ros,
        "cv_bridge": cv_bridge,
        "sensor_msgs": sensor_msgs,
        "sensor_msgs.msg": sensor_msgs_msg,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs_msg,
    }.items():
        sys.modules[name] = mod
    return {"rospy": rospy, "params": params}

def main() -> int:
    stubs = install_stubs()
    from insulator_vision.ros1_node import InsulatorInspector  # noqa: E402

    node = InsulatorInspector()
    if node.image_topic != "/front_camera/image_raw":
        print("FAIL: image_topic ")
        return 1
    if not hasattr(node.pub, "published"):
        print("FAIL: ")
        return 1

    K = [600.0, 0.0, 480.0, 0.0, 600.0, 360.0, 0.0, 0.0, 1.0]
    node.on_info(_CameraInfo(K, "front_camera"))

    failures = 0
    for seed, front in ((1, True), (0, False)):
        node = InsulatorInspector()
        node.on_info(_CameraInfo(K, "front_camera"))
        frame, gt = render_pylon_scene(seed, front=front)
        node.on_image(_Image(frame, "front_camera", 100.0 + seed))

        if not node.pub.published:
            print("FAIL: seed %d — " % seed)
            failures += 1
            continue
        snap = json.loads(node.pub.published[-1].data)
        got = {(r["number"], r["color"], r["status"]) for r in snap["insulators"]}
        want = {(i["number"], i["color"], i["status"]) for i in gt["insulators"]}
        if got != want:
            print("FAIL: seed %d — %s, %s" % (seed, sorted(got), sorted(want)))
            failures += 1
        if snap["count"] != 4:
            print("FAIL: seed %d — count=%d" % (seed, snap["count"]))
            failures += 1

    snap = json.loads(node.pub.published[-1].data)
    if "insulators" not in snap or "pylons" not in snap:
        print("FAIL: JSON ")
        failures += 1

    print(":", "OK" if failures == 0 else " ")
    return 0 if failures == 0 else 1

if __name__ == "__main__":
    sys.exit(main())
