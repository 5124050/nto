#!/usr/bin/env python3
"""Web UI for the insulator inspection mission.

Two modes:
  * --mock: no ROS, generates demo data;
  * default: ROS 1, subscribes to /insulators (JSON in std_msgs/String),
    publishes mission commands to /mission/control, reads the ArUco map
    from /aruco_map/map (aruco_pose/MarkerArray).

Usage:
    python3 webapp/server.py --mock --port 8080
    python3 webapp/server.py --port 8080

UI: http://localhost:8080
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")

STATUS_COLORS = {
    "ok": "#2e2e2e",
    "wear": "#8a4b1f",
    "defect": "#c62828",
}


class AppState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.insulators: Dict[str, Dict[str, Any]] = {}
        self.pylons: Dict[str, Dict[str, Any]] = {}
        self.map_info: Optional[Dict[str, Any]] = None
        self.mission = {"state": "idle", "started": None, "message": ""}
        self.mode = "mock"
        self.rev = 0

    def apply_snapshot(self, snap: Dict[str, Any]) -> None:
        with self.lock:
            for rec in snap.get("insulators", []):
                key = "%s/%s" % (rec.get("pylon_id"), rec.get("number"))
                self.insulators[key] = rec
            for p in snap.get("pylons", []):
                pid = p.get("pylon_id")
                if pid is None:
                    continue
                prev = self.pylons.get(pid, {})
                self.pylons[pid] = {
                    "pylon_id": pid,
                    "x": p.get("x", prev.get("x")),
                    "y": p.get("y", prev.get("y")),
                    "numbering": p.get("numbering", prev.get("numbering", "unknown")),
                }
            self.rev += 1

    def set_mission(self, state: str, message: str = "") -> None:
        with self.lock:
            self.mission = {"state": state, "started": time.time(), "message": message}
            self.rev += 1

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "rev": self.rev,
                "mode": self.mode,
                "mission": dict(self.mission),
                "pylons": list(self.pylons.values()),
                "insulators": list(self.insulators.values()),
                "map": self.map_info,
                "status_colors": STATUS_COLORS,
            }


STATE = AppState()


class RosBridge:
    def __init__(self, args: argparse.Namespace) -> None:
        import rospy
        from std_msgs.msg import String

        self.rospy = rospy
        self.node_name = "insulator_webapp"
        rospy.init_node(self.node_name, anonymous=True, disable_signals=True)
        self._String = String

        self.sub = rospy.Subscriber(args.insulators_topic, String, self.on_insulators,
                                    queue_size=10)
        self.cmd_pub = rospy.Publisher(args.control_topic, String, queue_size=10)

        try:
            from aruco_pose.msg import MarkerArray

            self.sub_map = rospy.Subscriber(args.map_topic, MarkerArray, self.on_map,
                                            queue_size=2)
        except Exception as exc:
            rospy.logwarn("ArUco map is unavailable: %s", exc)

        self.thread = threading.Thread(target=rospy.spin, daemon=True)
        self.thread.start()

    def on_insulators(self, msg) -> None:
        try:
            STATE.apply_snapshot(json.loads(msg.data))
        except Exception:
            pass

    def on_map(self, msg) -> None:
        markers = list(getattr(msg, "markers", []) or [])
        if not markers:
            with STATE.lock:
                STATE.map_info = None
            return

        half = max(float(m.length) for m in markers) / 2.0
        xs = [float(m.pose.position.x) for m in markers]
        ys = [float(m.pose.position.y) for m in markers]
        x0, x1 = min(xs) - half, max(xs) + half
        y0, y1 = min(ys) - half, max(ys) + half

        resolution = 0.05
        width = max(1, int(math.ceil((x1 - x0) / resolution)))
        height = max(1, int(math.ceil((y1 - y0) / resolution)))

        with STATE.lock:
            STATE.map_info = {
                "width": width,
                "height": height,
                "resolution": resolution,
                "origin": [x0, y0],
            }

    def command(self, cmd: str) -> None:
        msg = self._String()
        msg.data = cmd
        self.cmd_pub.publish(msg)


def mock_worker() -> None:
    rng = random.Random(7)
    colors = ["black", "brown", "red"]
    state = "idle"
    pylons = [{"pylon_id": "pylon_%d" % i, "x": 0.0, "y": 0.0, "numbering": "front"}
              for i in (1, 2, 3)]

    def layout():
        angle = rng.uniform(-math.pi, math.pi)
        step = rng.uniform(2.5, 4.0)
        for i, p in enumerate(pylons):
            p["x"] = round(i * step * math.cos(angle), 2)
            p["y"] = round(i * step * math.sin(angle), 2)
            p["numbering"] = rng.choice(["front", "front", "back"])

    layout()

    while True:
        time.sleep(0.6)
        with STATE.lock:
            state = STATE.mission["state"]
        if state != "running":
            continue

        snap = {"pylons": pylons, "insulators": []}
        for p in pylons:
            for n in (1, 2, 3, 4):
                if rng.random() < 0.85:
                    c = rng.choice(colors)
                    snap["insulators"].append({
                        "pylon_id": p["pylon_id"], "x": p["x"], "y": p["y"],
                        "number": n, "color": c,
                        "status": {"black": "ok", "brown": "wear", "red": "defect"}[c],
                        "confidence": round(rng.uniform(0.6, 0.99), 2),
                    })
        STATE.apply_snapshot(snap)


class Handler(BaseHTTPRequestHandler):
    server_version = "InsulatorWeb/1.0"

    def log_message(self, fmt: str, *args: Any) -> None:
        pass

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _file(self, name: str, ctype: str) -> None:
        path = os.path.join(STATIC, name)
        if not os.path.isfile(path):
            self._send(404, b"not found", "text/plain; charset=utf-8")
            return
        with open(path, "rb") as f:
            self._send(200, f.read(), ctype)

    def do_GET(self) -> None:
        if self.path in ("/", "/index.html"):
            self._file("index.html", "text/html; charset=utf-8")
        elif self.path == "/app.js":
            self._file("app.js", "application/javascript; charset=utf-8")
        elif self.path == "/style.css":
            self._file("style.css", "text/css; charset=utf-8")
        elif self.path == "/api/state":
            self._send(200, json.dumps(STATE.snapshot(), ensure_ascii=False).encode("utf-8"),
                       "application/json; charset=utf-8")
        elif self.path.startswith("/api/stream"):
            self.stream()
        else:
            self._send(404, b"not found", "text/plain; charset=utf-8")

    def do_POST(self) -> None:
        if not self.path.startswith("/api/mission"):
            self._send(404, b"not found", "text/plain; charset=utf-8")
            return
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            payload = {}
        cmd = str(payload.get("command", "")).lower()
        if cmd not in ("start", "stop", "kill"):
            self._send(400, b'{"error":"command must be start|stop|kill"}',
                       "application/json; charset=utf-8")
            return

        if STATE.mode == "ros":
            try:
                STATE.ros.command(cmd)
            except Exception as exc:
                self._send(500, json.dumps({"error": str(exc)}).encode("utf-8"),
                           "application/json; charset=utf-8")
                return

        new_state = {"start": "running", "stop": "stopped", "kill": "killed"}[cmd]
        STATE.set_mission(new_state, cmd)
        self._send(200, json.dumps({"ok": True, "state": new_state}).encode("utf-8"),
                   "application/json; charset=utf-8")

    def stream(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        last_rev = -1
        try:
            while True:
                snap = STATE.snapshot()
                if snap["rev"] != last_rev:
                    last_rev = snap["rev"]
                    data = "data: " + json.dumps(snap, ensure_ascii=False) + "\n\n"
                    self.wfile.write(data.encode("utf-8"))
                    self.wfile.flush()
                time.sleep(0.3)
        except (BrokenPipeError, ConnectionResetError):
            return


def create_server(host: str, port: int, tries: int = 10):
    ports_in_use = (98, 48, 10048)
    tries = max(1, int(tries))
    last_exc = None
    for candidate in range(port, port + tries):
        try:
            return ThreadingHTTPServer((host, candidate), Handler), candidate
        except OSError as exc:
            if getattr(exc, "errno", None) not in ports_in_use:
                raise
            last_exc = exc
            print("Port %d is busy, trying %d..." % (candidate, candidate + 1),
                  flush=True)
    raise SystemExit(
        "Could not bind ports %d..%d (%s).\n"
        "Free the port: sudo lsof -i :%d   or pass another one: --port 8081"
        % (port, port + tries - 1, last_exc, port))


def main() -> int:
    ap = argparse.ArgumentParser(description="Insulator inspection web UI")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--max-port-tries", type=int, default=10,
                    help="how many next ports to try if --port is busy")
    ap.add_argument("--mock", action="store_true", help="demo data without ROS")
    ap.add_argument("--insulators-topic", default="/insulators")
    ap.add_argument("--control-topic", default="/mission/control")
    ap.add_argument("--map-topic", default="/aruco_map/map")
    args = ap.parse_args()

    server, port = create_server(args.host, args.port, args.max_port_tries)

    if args.mock:
        STATE.mode = "mock"
        threading.Thread(target=mock_worker, daemon=True).start()
    else:
        bridge = RosBridge(args)
        STATE.mode = "ros"
        STATE.ros = bridge

    print("UI: http://localhost:%d  (mode: %s)" % (port, STATE.mode), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())