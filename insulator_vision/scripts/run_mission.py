#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import os
import signal
import subprocess
import sys
import time
import yaml

try:
    import rospy
except ImportError:
    rospy = None

import rosgraph

def log(msg, level="INFO"):
    ts = time.strftime("%H:%M:%S")
    print(f"[{ts}] [{level}] {msg}", flush=True)

def wait_for_master(timeout=30.0):
    if not rosgraph.is_master_online():
        log(" ROS master...", "WARN")
    start = time.time()
    while not rosgraph.is_master_online():
        if time.time() - start > timeout:
            raise RuntimeError("ROS master %.0f " % timeout)
        time.sleep(0.5)
    log("ROS master .")

def wait_for_topic(topic, timeout=30.0):
    start = time.time()
    while time.time() - start < timeout:
        try:
            publishers = rosgraph.Master("/run_mission").getSystemState()[0]
        except Exception:
            time.sleep(0.3)
            continue
        if topic in publishers:
            log(f" {topic} .")
            return True
        time.sleep(0.3)
    log(f" {topic} {timeout:.0f} ", "WARN")
    return False

def load_config(path):
    with open(path, "r") as f:
        return yaml.safe_load(f)

class NodeRunner:
    def __init__(self, name, cmd, restart=False):
        self.name = name
        self.cmd = cmd
        self.restart = restart
        self.proc = None
        self._stopping = False

    def start(self):
        log(f" {self.name}: {' '.join(self.cmd)}")
        self.proc = subprocess.Popen(self.cmd, stdout=sys.stdout, stderr=sys.stderr)

    def is_alive(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self):
        self._stopping = True
        if self.proc and self.proc.poll() is None:
            log(f" {self.name} (pid {self.proc.pid})")
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                log(f"{self.name} , kill", "WARN")
                self.proc.kill()
                self.proc.wait()

    def maybe_restart(self):
        if self.restart and not self._stopping and not self.is_alive():
            log(f"{self.name} , ...", "WARN")
            self.start()

def main():
    parser = argparse.ArgumentParser(description=" ")
    parser.add_argument("--config", default="config/mission.yaml")
    parser.add_argument("--no-restart", action="store_true")
    parser.add_argument("--roscore", action="store_true")
    args = parser.parse_args()

    if not os.path.isfile(args.config):
        log(f" : {args.config}", "ERR")
        sys.exit(1)

    cfg = load_config(args.config)
    vision = cfg.get("vision", {})
    flight = cfg.get("flight", {})
    nodes = cfg.get("nodes", {})

    roscore_proc = None
    if args.roscore and not rosgraph.is_master_online():
        log(" roscore...")
        roscore_proc = subprocess.Popen(["roscore"])

    try:
        wait_for_master()
    except RuntimeError as e:
        log(str(e), "ERR")
        if roscore_proc:
            roscore_proc.terminate()
        sys.exit(1)

    wait_for_topic("/mavros/state", timeout=flight.get("mavros_wait", 20))

    rosrun = ["rosrun", "insulator_vision"]

    vision_cmd = rosrun + [
        "inspector_node",
        "_image_topic:=" + vision.get("image_topic", "/front_camera/image_raw"),
        "_camera_info_topic:=" + vision.get("camera_info_topic", "/front_camera/camera_info"),
        "_output_topic:=" + vision.get("output_topic", "/insulators"),
        "_map_frame:=" + vision.get("map_frame", "aruco_map"),
        "_min_confidence:=" + str(vision.get("min_confidence", 0.35)),
        "_publish_period:=" + str(vision.get("publish_period", 0.5)),
        "_publish_image:=" + str(vision.get("publish_image", False)).lower(),
    ]

    flight_cmd = rosrun + [
        "flight_inspector_node.py",
        "_takeoff_alt:=" + str(flight.get("takeoff_alt", 2.5)),
        "_inspect_alt:=" + str(flight.get("inspect_alt", 2.0)),
        "_hover_time:=" + str(flight.get("hover_time", 3.0)),
        "_min_confidence:=" + str(flight.get("min_confidence", 0.35)),
        "_arrival_tol:=" + str(flight.get("arrival_tol", 0.4)),
        "_start_pos:=" + str(flight.get("start_pos", [0.0, 0.0, 0.0])).replace(" ", ""),
        "_map_min_x:=" + str(flight.get("map_min_x", 0.0)),
        "_map_max_x:=" + str(flight.get("map_max_x", 10.0)),
        "_map_min_y:=" + str(flight.get("map_min_y", 0.0)),
        "_map_max_y:=" + str(flight.get("map_max_y", 10.0)),
        "_auto_start:=" + str(flight.get("auto_start", False)).lower(),
        "_control_topic:=" + str(flight.get("control_topic", "/mission/control")),
        "_search_step:=" + str(flight.get("search_step", 3.0)),
        "_search_radius:=" + str(flight.get("search_radius", 15.0)),
        "_search_patience:=" + str(flight.get("search_patience", 4)),
        "_inspect_offset:=" + str(flight.get("inspect_offset", 2.0)),
        "_inspect_yaw_mode:=" + flight.get("inspect_yaw_mode", "auto"),
        "_inspect_yaw_fixed:=" + str(flight.get("inspect_yaw_fixed", 0.0)),
    ]

    runner_vision = NodeRunner(
        "inspector_node", vision_cmd,
        restart=not args.no_restart and nodes.get("restart_vision", True))
    runner_flight = NodeRunner(
        "flight_inspector_node", flight_cmd,
        restart=not args.no_restart and nodes.get("restart_flight", False))

    stopping = {"flag": False}

    def _sig_handler(signum, frame):
        stopping["flag"] = True
        log(" , ...", "WARN")

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    try:
        runner_vision.start()
        time.sleep(1.5)
        runner_flight.start()

        while not stopping["flag"]:
            runner_vision.maybe_restart()
            runner_flight.maybe_restart()
            if runner_flight.proc and runner_flight.proc.poll() == 0:
                log(" .", "INFO")
                break
            time.sleep(1.0)
    finally:
        runner_flight.stop()
        runner_vision.stop()
        if roscore_proc:
            log(" roscore...")
            roscore_proc.terminate()
            roscore_proc.wait(timeout=5)
        log(" .")

if __name__ == "__main__":
    main()