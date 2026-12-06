#!/usr/bin/env python3
import os
import math
import random
import json
import struct

import rospy
from gazebo_msgs.srv import SpawnModel, DeleteModel
from geometry_msgs.msg import Pose

# ------------------------- Configuration -------------------------
MODELS_PATH = os.path.expanduser("~/catkin_ws/src/sitl_gazebo/models")
ARUCO_MAP_PATH = os.path.expanduser("~/catkin_ws/src/clover/aruco_pose/map/aruco_map.txt")

MODEL_SCALES = {
    "LEP":          0.001,
    "ISOLCH":       0.001,
    "ISOLKR":       0.001,
    "ISOLKO":       0.001,
    "SINIIKVADRAT": 0.001,
}

SPAWN_ANCHOR = "base"

# Insulator attachment points (x, y, z) relative to pole anchor
INSULATOR_OFFSETS = [
    ( 0.6,  0.0, 1.03),  # 1: top right (front view), top at traverse bottom
    (-0.6,  0.0, 1.03),  # 2: top left
    (-0.6,  0.0, 0.73),  # 3: bottom left
    ( 0.6,  0.0, 0.73),  # 4: bottom right
]

SQUARE_OFFSET = (0.0, -0.25, 0.5)
POLE_YAW_OFFSET = math.pi / 2.0

COLOR_TO_MODEL = {"black": "ISOLCH", "brown": "ISOLKR", "red": "ISOLKO"}
COLOR_TO_STATE = {"black": "ok", "brown": "wear", "red": "defect"}

WIRE_RADIUS = 0.003 # Thinner wire
WIRE_INSET = 0.03   # Embed wire ends 3cm inside the insulators so they don't poke out

# ------------------------- Math Helpers -------------------------
def normalize(v):
    norm = math.sqrt(sum(x * x for x in v))
    return tuple(x / norm for x in v) if norm > 0 else (0.0, 0.0, 0.0)

def cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])

def dot(a, b):
    return sum(x * y for x, y in zip(a, b))

def quaternion_from_z_to_direction(direction):
    z = (0.0, 0.0, 1.0)
    d = normalize(direction)
    dot_val = dot(z, d)
    if dot_val > 0.999999:
        return (0.0, 0.0, 0.0, 1.0)
    if dot_val < -0.999999:
        return (1.0, 0.0, 0.0, 0.0)
    axis = normalize(cross(z, d))
    angle = math.acos(dot_val)
    half = angle / 2.0
    sin_half = math.sin(half)
    return (axis[0]*sin_half, axis[1]*sin_half, axis[2]*sin_half, math.cos(half))

def get_aruco_bounds(map_path):
    min_x, max_x = float('inf'), float('-inf')
    min_y, max_y = float('inf'), float('-inf')
    if not os.path.exists(map_path):
        return -4.0, 4.0, -4.0, 4.0
    with open(map_path, 'r') as f:
        for line in f:
            if line.startswith('#') or not line.strip(): continue
            parts = line.split()
            if len(parts) >= 5:
                x, y = float(parts[2]), float(parts[3])
                min_x, max_x = min(min_x, x), max(max_x, x)
                min_y, max_y = min(min_y, y), max(max_y, y)
    return min_x, max_x, min_y, max_y

raw_min_x, raw_max_x, raw_min_y, raw_max_y = get_aruco_bounds(ARUCO_MAP_PATH)
MARGIN = 1.0 
MAP_X_MIN = raw_min_x + MARGIN
MAP_X_MAX = raw_max_x - MARGIN
MAP_Y_MIN = raw_min_y + MARGIN
MAP_Y_MAX = raw_max_y - MARGIN

# ------------------------- STL Parsing -------------------------
def read_stl_bounds(stl_path):
    with open(stl_path, 'rb') as f:
        head = f.read(80)
        f.seek(0)
        if head[:5].lower() == b'solid':
            text = f.read().decode('ascii', errors='ignore')
            mins = [float('inf')] * 3
            maxs = [float('-inf')] * 3
            for line in text.splitlines():
                p = line.strip().split()
                if p and p[0].lower() == 'vertex' and len(p) >= 4:
                    for i in range(3):
                        v = float(p[i + 1])
                        mins[i] = min(mins[i], v)
                        maxs[i] = max(maxs[i], v)
            return mins, maxs
        f.seek(80)
        n = struct.unpack('<I', f.read(4))[0]
        mins = [float('inf')] * 3
        maxs = [float('-inf')] * 3
        for _ in range(n):
            data = f.read(50)
            if len(data) < 50: break
            verts = struct.unpack('<9f', data[12:48])
            for tri in range(3):
                for j in range(3):
                    v = verts[tri * 3 + j]
                    mins[j] = min(mins[j], v)
                    maxs[j] = max(maxs[j], v)
        return mins, maxs

_ANCHOR_CACHE = {}

def get_anchor_offset(model_name):
    if model_name in _ANCHOR_CACHE: return _ANCHOR_CACHE[model_name]
    stl = os.path.join(MODELS_PATH, model_name, "meshes", model_name + ".stl")
    if not os.path.exists(stl):
        _ANCHOR_CACHE[model_name] = (0.0, 0.0, 0.0)
        return _ANCHOR_CACHE[model_name]
    mins, maxs = read_stl_bounds(stl)
    s = MODEL_SCALES.get(model_name, 1.0)
    cx = (mins[0] + maxs[0]) / 2.0 * s
    cy = (mins[1] + maxs[1]) / 2.0 * s
    cz = mins[2] * s if SPAWN_ANCHOR == "base" else (mins[2] + maxs[2]) / 2.0 * s
    _ANCHOR_CACHE[model_name] = (cx, cy, cz)
    return _ANCHOR_CACHE[model_name]

def spawn_pose(model_name, x, y, z, yaw):
    cx, cy, cz = get_anchor_offset(model_name)
    c, s = math.cos(yaw), math.sin(yaw)
    rx = cx * c - cy * s
    ry = cx * s + cy * c
    p = Pose()
    p.position.x = x - rx
    p.position.y = y - ry
    p.position.z = z - cz
    p.orientation.z = math.sin(yaw / 2.0)
    p.orientation.w = math.cos(yaw / 2.0)
    return p

def load_sdf(model_name):
    path = os.path.join(MODELS_PATH, model_name, model_name + ".sdf")
    with open(path, "r") as f:
        return f.read()

def rotate_2d(dx, dy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return dx * c - dy * s, dx * s + dy * c

def inside_map(x, y):
    return (MAP_X_MIN <= x <= MAP_X_MAX and MAP_Y_MIN <= y <= MAP_Y_MAX)

def generate_layout():
    for _ in range(10000):
        theta = random.uniform(0.0, 2.0 * math.pi)
        total = random.uniform(5.0, 10.0)
        d12 = random.uniform(1.0, total - 1.0)
        d23 = total - d12
        if d23 < 1.0: continue
        x1 = random.uniform(MAP_X_MIN, MAP_X_MAX)
        y1 = random.uniform(MAP_Y_MIN, MAP_Y_MAX)
        dx, dy = math.cos(theta), math.sin(theta)
        x2, y2 = x1 + d12 * dx, y1 + d12 * dy
        x3, y3 = x2 + d23 * dx, y2 + d23 * dy
        if not (inside_map(x1, y1) and inside_map(x2, y2) and inside_map(x3, y3)): continue
        ok = True
        for (px, py) in [(x1, y1), (x2, y2), (x3, y3)]:
            for (ox, oy, _) in INSULATOR_OFFSETS:
                rx, ry = rotate_2d(ox, oy, theta + POLE_YAW_OFFSET)
                if not inside_map(px + rx, py + ry):
                    ok = False; break
            if not ok: break
        if ok:
            return theta, d12, d23, [(x1, y1), (x2, y2), (x3, y3)]
    raise RuntimeError("Failed to place poles inside map.")

# ------------------------- Main -------------------------
def main():
    rospy.init_node("lep_spawner")
    rospy.loginfo("Waiting for /gazebo/spawn_sdf_model ...")
    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=180)
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)

    try:
        delete = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        names = ["lep_1", "lep_2", "lep_3"] + \
                ["ins_{}_{}".format(i+1, j+1) for i in range(3) for j in range(4)] + \
                ["sq_1", "sq_2", "sq_3"] + \
                ["wire_{}_{}".format(i+1, j+1) for i in range(2) for j in range(4)]
        for name in names:
            try: delete(name)
            except rospy.ServiceException: pass
    except rospy.ServiceException:
        pass

    theta, d12, d23, poles = generate_layout()
    pole_yaw = theta + POLE_YAW_OFFSET
    rospy.loginfo("Layout: yaw=%.1f deg, d12=%.2f, d23=%.2f", math.degrees(theta), d12, d23)

    colors = ["black"] * 4 + ["brown"] * 4 + ["red"] * 4
    random.shuffle(colors)

    lep_sdf = load_sdf("LEP")
    sq_sdf = load_sdf("SINIIKVADRAT")
    
    insulator_positions = [] 

    gt = {"poles": [], "line": {"yaw": round(theta, 6), "d12": round(d12, 6), "d23": round(d23, 6)}, "anchor": SPAWN_ANCHOR,
          "map_bounds": {"min_x": MAP_X_MIN, "max_x": MAP_X_MAX, "min_y": MAP_Y_MIN, "max_y": MAP_Y_MAX}}

    for i, (x, y) in enumerate(poles):
        # 1. Spawn Pole
        spawn("lep_{}".format(i+1), lep_sdf, "", spawn_pose("LEP", x, y, 0.0, pole_yaw), "world")
        
        # 2. Spawn Blue Square
        sq_rx, sq_ry = rotate_2d(SQUARE_OFFSET[0], SQUARE_OFFSET[1], pole_yaw)
        sq_x, sq_y, sq_z = x + sq_rx, y + sq_ry, SQUARE_OFFSET[2]
        spawn("sq_{}".format(i+1), sq_sdf, "", spawn_pose("SINIIKVADRAT", sq_x, sq_y, sq_z, pole_yaw), "world")

        pole_gt = {
            "id": i + 1, "position": [round(x, 6), round(y, 6)],
            "front_yaw": round(theta, 6), "insulators": [],
            "blue_square": {"position": [round(sq_x, 6), round(sq_y, 6)], "yaw": round(pole_yaw, 6)}
        }

        # 3. Spawn Insulators
        current_pole_insulators = []
        for j, (ox, oy, oz) in enumerate(INSULATOR_OFFSETS):
            rx, ry = rotate_2d(ox, oy, pole_yaw)
            ix, iy = x + rx, y + ry
            color = colors[i * 4 + j]
            model_name = COLOR_TO_MODEL[color]
            
            spawn("ins_{}_{}".format(i+1, j+1), load_sdf(model_name), "", spawn_pose(model_name, ix, iy, oz, pole_yaw), "world")
            
            current_pole_insulators.append((ix, iy, oz))
            pole_gt["insulators"].append({"id": j + 1, "color": color, "state": COLOR_TO_STATE[color]})
            
        insulator_positions.append(current_pole_insulators)
        gt["poles"].append(pole_gt)

    # 4. Generate and Spawn Wires (Exact mathematical endpoints)
    rospy.loginfo("Spawning wires...")
    gt["wires"] = []
    
    for i in range(2): 
        for j in range(4): 
            p1 = insulator_positions[i][j]
            p2 = insulator_positions[i+1][j]
            
            # Vector from p1 to p2
            dx, dy, dz = p2[0]-p1[0], p2[1]-p1[1], p2[2]-p1[2]
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            
            if dist < 1e-4: continue
            
            # Direction vector (unit)
            dir_x, dir_y, dir_z = dx/dist, dy/dist, dz/dist
            
            # Calculate exact start and end points slightly embedded in the insulator
            start_x = p1[0] + dir_x * WIRE_INSET
            start_y = p1[1] + dir_y * WIRE_INSET
            start_z = p1[2] + dir_z * WIRE_INSET
            
            end_x = p2[0] - dir_x * WIRE_INSET
            end_y = p2[1] - dir_y * WIRE_INSET
            end_z = p2[2] - dir_z * WIRE_INSET
            
            # New midpoint and length based on embedded endpoints
            mx = (start_x + end_x) / 2.0
            my = (start_y + end_y) / 2.0
            mz = (start_z + end_z) / 2.0
            wire_length = dist - (2 * WIRE_INSET)
            
            # Orientation pointing from p1 to p2
            qx, qy, qz, qw = quaternion_from_z_to_direction((dx, dy, dz))
            
            wire_sdf = f"""<?xml version="1.0"?>
<sdf version="1.7">
  <model name="wire_{i+1}_{j+1}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry><cylinder><radius>{WIRE_RADIUS}</radius><length>{wire_length}</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""
            
            p = Pose()
            p.position.x, p.position.y, p.position.z = mx, my, mz
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = qx, qy, qz, qw
            
            spawn("wire_{}_{}".format(i+1, j+1), wire_sdf, "", p, "world")
            
            gt["wires"].append({
                "from_pole": i+1, "to_pole": i+2, "insulator_id": j+1,
                "start": [round(v, 4) for v in p1], "end": [round(v, 4) for v in p2]
            })

    out = os.path.expanduser("~/Desktop/lep_gt_spawned.json")
    with open(out, "w") as f:
        json.dump(gt, f, indent=2)
    rospy.loginfo("Ground truth saved: %s", out)
    rospy.loginfo("Done. 3 poles, 12 insulators, 3 squares, 8 wires.")

if __name__ == "__main__":
    main()