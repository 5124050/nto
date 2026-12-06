#!/usr/bin/env python3
import json
import math
import threading
import time

import rospy
from clover import srv
from mavros_msgs.srv import CommandBool
from std_srvs.srv import Trigger
from std_msgs.msg import String


class FlightInspector:
    def __init__(self):
        rospy.init_node('flight_inspector_node')

        # Service proxies
        self.get_telemetry = rospy.ServiceProxy('get_telemetry', srv.GetTelemetry)
        self.navigate = rospy.ServiceProxy('navigate', srv.Navigate)
        self.land = rospy.ServiceProxy('land', Trigger)
        self.set_yaw = rospy.ServiceProxy('set_yaw', srv.SetYaw)

        # Parameters
        self.takeoff_alt = rospy.get_param('~takeoff_alt', 2.5)
        self.inspect_alt = rospy.get_param('~inspect_alt', 2.0)
        self.hover_time = rospy.get_param('~hover_time', 3.0)
        self.min_confidence = rospy.get_param('~min_confidence', 0.35)
        self.arrival_tol = rospy.get_param('~arrival_tol', 0.6)
        self.start_pos = rospy.get_param('~start_pos', [0.0, 0.0, 0.0])
        self.auto_start = bool(rospy.get_param('~auto_start', False))
        self.control_topic = rospy.get_param('~control_topic', '/mission/control')

        # Search parameters
        self.search_step = rospy.get_param('~search_step', 2.0)
        self.search_patience = rospy.get_param('~search_patience', 20)
        self.inspect_offset = rospy.get_param('~inspect_offset', 2.0)

        # Map boundaries
        self.map_min_x = rospy.get_param('~map_min_x', 0.0)
        self.map_max_x = rospy.get_param('~map_max_x', 10.0)
        self.map_min_y = rospy.get_param('~map_min_y', 0.0)
        self.map_max_y = rospy.get_param('~map_max_y', 10.0)

        # Vision
        rospy.Subscriber('/insulators', String, self._insulators_cb)
        self.result_pub = rospy.Publisher('/insulators', String, queue_size=10)
        rospy.Subscriber(self.control_topic, String, self._command_cb)

        # State
        self.lock = threading.Lock()
        self.pylons = {}
        self.observations = {}
        self.command = None

    def _command_cb(self, msg):
        cmd = str(msg.data).strip().lower()
        with self.lock:
            self.command = cmd
        rospy.loginfo("Mission command: %s", cmd)

    def _get_command(self):
        with self.lock:
            return self.command

    def _wait_for_start(self):
        if self.auto_start:
            rospy.loginfo("auto_start is enabled, taking off")
            return True
        rospy.loginfo("Waiting for 'start' on %s ...", self.control_topic)
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            cmd = self._get_command()
            if cmd == 'start':
                rospy.loginfo("Start command received")
                return True
            if cmd in ('stop', 'kill'):
                rospy.loginfo("Mission cancelled before takeoff")
                return False
            rate.sleep()
        return False

    def _disarm(self):
        try:
            rospy.wait_for_service('/mavros/cmd/arming', timeout=3.0)
            arming = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
            arming(False)
            rospy.logwarn("Kill switch: drone disarmed")
        except Exception as exc:
            rospy.logerr("Kill switch: cannot disarm: %s", exc)

    def _wait_disarm(self, timeout=20.0):
        start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < timeout:
            try:
                if not self.get_telemetry().armed:
                    return True
            except Exception:
                pass
            rospy.sleep(0.5)
        return False

    def _finish_interrupted(self):
        cmd = self._get_command()
        if cmd == 'kill':
            self._disarm()
            self._wait_disarm(timeout=5.0)
        else:
            rospy.logwarn("Stop command: landing at the current position")
            try:
                self.land()
            except rospy.ServiceException as exc:
                rospy.logerr("Landing failed: %s", exc)
            self._wait_disarm(timeout=20.0)
        self._publish_final()

    def _insulators_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        now = rospy.Time.now().to_sec()
        with self.lock:
            for pyl in data.get('pylons', []):
                pid = pyl.get('pylon_id')
                x = pyl.get('x')
                y = pyl.get('y')

                if not pid or x is None or y is None:
                    continue

                if pid not in self.pylons:
                    self.pylons[pid] = {
                        'x': float(x),
                        'y': float(y),
                        'inspected': False,
                        'seen_at': now,
                    }
                    rospy.loginfo("New pylon %s at (%.1f, %.1f)", pid, x, y)
                else:
                    self.pylons[pid]['seen_at'] = now

            for ins in data.get('insulators', []):
                conf = ins.get('confidence', 0.0)
                if conf < self.min_confidence:
                    continue
                if ins.get('x') is None or ins.get('y') is None:
                    continue
                pid = ins.get('pylon_id')
                number = ins.get('number')
                if pid is None or number is None:
                    continue
                key = (pid, number)
                old = self.observations.get(key)
                if old is None or conf > old.get('confidence', 0.0):
                    self.observations[key] = ins

    def _wait_arrival(self, tolerance=0.2, timeout=30):
        start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < timeout:
            telem = self.get_telemetry(frame_id='navigate_target')
            if math.sqrt(telem.x**2 + telem.y**2 + telem.z**2) < tolerance:
                return True
            rospy.sleep(0.2)
        return False

    def _navigate_wait(self, x, y, z, yaw=float('nan'), speed=1.0, frame_id='aruco_map'):
        rospy.loginfo("Flying to (%.1f, %.1f, %.1f) in %s", x, y, z, frame_id)
        self.navigate(x=x, y=y, z=z, yaw=yaw, speed=speed, frame_id=frame_id)
        return self._wait_arrival(self.arrival_tol)

    def _hover_at(self, x, y, z, yaw, seconds):
        rate = rospy.Rate(10)
        end = rospy.Time.now() + rospy.Duration(seconds)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.navigate(x=x, y=y, z=z, yaw=yaw, speed=0.5, frame_id='aruco_map')
            rate.sleep()

    def _scan_pattern(self):
        step = self.search_step
        x_vals = []
        x = self.map_min_x
        while x <= self.map_max_x + 1e-6:
            x_vals.append(x)
            x += step
        y_vals = []
        y = self.map_min_y
        while y <= self.map_max_y + 1e-6:
            y_vals.append(y)
            y += step

        for i, y in enumerate(y_vals):
            if i % 2 == 0:
                for x in x_vals:
                    yield (x, y)
            else:
                for x in reversed(x_vals):
                    yield (x, y)

    def _inspect_point_for(self, px, py):
        dx = px - self.start_pos[0]
        dy = py - self.start_pos[1]
        d = math.hypot(dx, dy) or 1.0
        nx, ny = dx / d, dy / d
        ix = px - nx * self.inspect_offset
        iy = py - ny * self.inspect_offset
        yaw = math.atan2(py - iy, px - ix)
        return ix, iy, yaw

    def _inspect_pylon(self, pid):
        with self.lock:
            p = dict(self.pylons[pid])
        ix, iy, yaw = self._inspect_point_for(p['x'], p['y'])
        rospy.loginfo("Inspecting %s: point (%.1f, %.1f)", pid, ix, iy)
        if not self._navigate_wait(ix, iy, self.inspect_alt, yaw, speed=1.0):
            return False
        self._hover_at(ix, iy, self.inspect_alt, yaw, self.hover_time)
        with self.lock:
            self.pylons[pid]['inspected'] = True
        return True

    def _pick_next_pylon(self, current_xy):
        with self.lock:
            candidates = []
            for pid, p in self.pylons.items():
                if p['inspected']:
                    continue
                if p['x'] is None or p['y'] is None:
                    continue
                candidates.append((pid, p))

        if not candidates:
            return None

        def dist(item):
            p = item[1]
            return (p['x'] - current_xy[0])**2 + (p['y'] - current_xy[1])**2

        candidates.sort(key=dist)
        return candidates[0][0]

    def run(self):
        if not self._wait_for_start():
            return

        rospy.loginfo("Takeoff to %.1f m", self.takeoff_alt)
        self.navigate(x=0, y=0, z=self.takeoff_alt, speed=0.5, frame_id='body', auto_arm=True)
        self._wait_arrival(timeout=20)

        no_new = 0
        scan = self._scan_pattern()
        cur_xy = (self.start_pos[0], self.start_pos[1])

        while not rospy.is_shutdown():
            if self._get_command() in ('stop', 'kill'):
                self._finish_interrupted()
                return

            pid = self._pick_next_pylon(cur_xy)
            if pid is not None:
                self._inspect_pylon(pid)
                cur_xy = (self.pylons[pid]['x'], self.pylons[pid]['y'])
                no_new = 0
                continue

            try:
                nxt = next(scan)
            except StopIteration:
                rospy.loginfo("Scan complete: reached map boundary.")
                break

            if self._get_command() in ('stop', 'kill'):
                self._finish_interrupted()
                return

            before = len(self.pylons)
            self._navigate_wait(nxt[0], nxt[1], self.inspect_alt, speed=1.0)
            self._hover_at(nxt[0], nxt[1], self.inspect_alt, float('nan'), 1.0)
            cur_xy = nxt

            with self.lock:
                after = len(self.pylons)
            if after == before:
                no_new += 1
                if no_new >= self.search_patience:
                    rospy.loginfo("No new pylons after %d steps -- stopping search.", no_new)
                    break
            else:
                no_new = 0

        if self._get_command() in ('stop', 'kill'):
            self._finish_interrupted()
            return

        rospy.loginfo("Returning to start...")
        self._navigate_wait(self.start_pos[0], self.start_pos[1], self.inspect_alt, speed=1.0)
        rospy.loginfo("Landing...")
        self.land()
        while not rospy.is_shutdown() and self.get_telemetry().armed:
            rospy.sleep(0.5)

        self._publish_final()

    def _publish_final(self):
        with self.lock:
            items = list(self.observations.values())
            pylons_map = {}
            for pid, p in self.pylons.items():
                pylons_map[pid] = {
                    'pylon_id': pid, 'x': p['x'], 'y': p['y'],
                    'numbering': 'front', 'insulators': []
                }
            for ins in items:
                pid = ins['pylon_id']
                if pid in pylons_map:
                    pylons_map[pid]['insulators'].append({
                        'number': ins['number'], 'color': ins['color'],
                        'status': ins['status'], 'confidence': ins['confidence']
                    })

        payload = {
            'stamp': rospy.Time.now().to_sec(),
            'frame_id': 'aruco_map',
            'count': len(items),
            'insulators': items,
            'pylons': list(pylons_map.values())
        }
        self.result_pub.publish(String(data=json.dumps(payload)))
        rospy.loginfo("Results published: %d insulators, %d pylons", len(items), len(pylons_map))


if __name__ == '__main__':
    try:
        FlightInspector().run()
    except rospy.ROSInterruptException:
        pass