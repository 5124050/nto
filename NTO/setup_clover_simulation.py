#!/usr/bin/env python3
"""Prepare Clover 5 simulation for the power-line inspection task.

The script makes four changes in the Clover catkin workspace:

1. generates an extended 12 x 12 ArUco map (0.33 m markers, 0.8 m step);
2. generates marker textures and a Gazebo world with those markers;
3. copies the LEP / insulator / plate models into Gazebo's model path;
4. adds a forward-looking inspection camera with a proper optical TF frame.

Run it once after cloning the repository:

    python3 ~/catkin_ws/src/nto/NTO/setup_clover_simulation.py

The script is idempotent: it can be run again after updating the repository.
"""

import os
import re
import shutil
import subprocess

import cv2
import numpy as np

# ------------------------- Configuration -------------------------
CATKIN_WS = os.path.expanduser("~/catkin_ws")
CLOVER_SRC = os.path.join(CATKIN_WS, "src", "clover")
CLOVER_DESC = os.path.join(CLOVER_SRC, "clover_description")
CLOVER_SIM = os.path.join(CLOVER_SRC, "clover_simulation")
XACRO_FILE = os.path.join(CLOVER_DESC, "urdf", "clover", "clover4.xacro")
CLOVER_LAUNCH = os.path.join(CLOVER_SRC, "clover", "launch", "clover.launch")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_SRC = os.path.join(REPO_ROOT, "NTO")
MODELS_DST = os.path.join(CATKIN_WS, "src", "sitl_gazebo", "models")
MODEL_NAMES = ["LEP", "ISOLCH", "ISOLKR", "ISOLKO", "SINIIKVADRAT"]

ARUCO_MAP_NAME = "aruco_map.txt"
ARUCO_MAP_PATH = os.path.join(CLOVER_SRC, "aruco_pose", "map", ARUCO_MAP_NAME)
ARUCO_MAP_ARGS = ["0.33", "12", "12", "0.8", "0.8", "0"]

TEX_MODEL_DIR = os.path.join(CLOVER_SIM, "models", "aruco_cmit_txt", "materials")
TEX_DIR = os.path.join(TEX_MODEL_DIR, "textures")

FWD_CAM_LINK = "front_camera_link"
FWD_CAM_OPTICAL = "front_camera_optical"
FWD_CAM_X, FWD_CAM_Y, FWD_CAM_Z = 0.10, 0.00, 0.02
# base_link -> optical frame: x right, y down, z forward
FWD_CAM_RPY = "-1.5707963 0 -1.5707963"

CAM_START = "<!-- BEGIN insulator_vision front camera -->"
CAM_END = "<!-- END insulator_vision front camera -->"
TF_START = "<!-- BEGIN insulator_vision front camera TF -->"
TF_END = "<!-- END insulator_vision front camera TF -->"


def write_file(path, content):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(content)
    print("[WRITE] " + path)


def read_file(path):
    with open(path, "r") as f:
        return f.read()


def strip_block(text, start, end):
    pattern = re.escape(start) + r".*?" + re.escape(end) + r"\s*"
    return re.sub(pattern, "", text, flags=re.DOTALL)


def generate_aruco_map():
    print("\n=== 1. Generating ArUco map (.txt) ===")
    os.makedirs(os.path.dirname(ARUCO_MAP_PATH), exist_ok=True)
    cmd = ["rosrun", "aruco_pose", "genmap.py"] + ARUCO_MAP_ARGS + [
        "-o", ARUCO_MAP_PATH, "--bottom-left"
    ]
    result = subprocess.run(cmd)
    if result.returncode != 0:
        print("[ERR] genmap.py failed. Is the Clover workspace sourced?")
        return
    if os.path.exists(ARUCO_MAP_PATH):
        print("[OK] map written to " + ARUCO_MAP_PATH)


def generate_aruco_textures():
    print("\n=== 2. Generating ArUco textures (256x256) ===")
    os.makedirs(TEX_DIR, exist_ok=True)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)

    for i in range(144):
        if hasattr(cv2.aruco, "generateImageMarker"):
            marker_img = cv2.aruco.generateImageMarker(aruco_dict, i, 256)
        else:  # OpenCV < 4.5.4
            marker_img = np.zeros((256, 256), dtype=np.uint8)
            cv2.aruco.drawMarker(aruco_dict, i, 256, marker_img, 1)
        img_path = os.path.join(TEX_DIR, "marker_%d.png" % i)
        cv2.imwrite(img_path, marker_img)

    print("[OK] Generated 144 textures in " + TEX_DIR)


def generate_world():
    print("\n=== 3. Generating Gazebo world ===")
    base_world_path = os.path.join(CLOVER_SIM, "resources", "worlds", "clover.world")
    out_world_path = os.path.join(CLOVER_SIM, "resources", "worlds", "clover_aruco.world")

    if not os.path.exists(base_world_path) or not os.path.exists(ARUCO_MAP_PATH):
        print("[ERR] Base world or map not found.")
        return

    base_world = read_file(base_world_path)
    markers_xml = ""
    count = 0

    with open(ARUCO_MAP_PATH, "r") as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            parts = line.split()
            if len(parts) >= 5:
                m_id = int(parts[0])
                length = float(parts[1])
                x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
                markers_xml += """
    <model name="aruco_%d">
      <static>true</static>
      <pose>%f %f %f 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>%f %f 0.001</size></box></geometry>
          <material>
            <texture>
              <uri>model://aruco_cmit_txt/materials/textures/marker_%d.png</uri>
              <repeat>1 1</repeat>
            </texture>
          </material>
        </visual>
      </link>
    </model>
""" % (m_id, x, y, z, length, length, m_id)
                count += 1

    out_world = (base_world.replace("</world>", markers_xml + "\n</world>")
                 if "</world>" in base_world else base_world + "\n" + markers_xml)
    write_file(out_world_path, out_world)
    print("[OK] World generated with %d markers." % count)


def install_models():
    print("\n=== 4. Installing LEP models ===")
    os.makedirs(MODELS_DST, exist_ok=True)
    for name in MODEL_NAMES:
        src = os.path.join(MODELS_SRC, name)
        dst = os.path.join(MODELS_DST, name)
        if not os.path.isdir(src):
            print("[ERR] model not found: " + src)
            continue
        shutil.copytree(src, dst, dirs_exist_ok=True)
        print("[OK] %s -> %s" % (name, dst))


def add_forward_camera():
    print("\n=== 5. Adding forward camera to xacro ===")
    if not os.path.exists(XACRO_FILE):
        print("[ERR] xacro file not found: " + XACRO_FILE)
        return

    content = read_file(XACRO_FILE)
    content = strip_block(content, CAM_START, CAM_END)
    # Remove the block generated by the first version of this script.
    content = re.sub(
        r"\n\s*<!-- Forward inspection camera -->.*?</gazebo>\s*",
        "\n", content, flags=re.DOTALL)
    content = strip_block(content, CAM_START, CAM_END)

    if FWD_CAM_OPTICAL in content or FWD_CAM_LINK in content:
        print("[WARN] an old forward-camera block was found. Remove it manually "
              "from %s and run the script again." % XACRO_FILE)
        return

    cam_xml = CAM_START + """
  <link name="%s">
    <inertial>
      <mass>0.001</mass>
      <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia>
    </inertial>
    <visual>
      <geometry><box size="0.02 0.03 0.02"/></geometry>
      <material name="grey"><color rgba="0.4 0.4 0.4 1"/></material>
    </visual>
    <collision>
      <geometry><box size="0.02 0.03 0.02"/></geometry>
    </collision>
  </link>
  <joint name="front_camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="%s"/>
    <origin xyz="%s %s %s" rpy="0 0 0"/>
  </joint>
  <gazebo reference="%s">
    <sensor type="camera" name="front_camera_sensor">
      <update_rate>30.0</update_rate>
      <camera name="front_camera">
        <horizontal_fov>1.047</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.05</near><far>50.0</far></clip>
      </camera>
      <plugin name="front_camera_controller" filename="libgazebo_ros_camera.so">
        <alwaysOn>true</alwaysOn>
        <cameraName>front_camera</cameraName>
        <imageTopicName>image_raw</imageTopicName>
        <cameraInfoTopicName>camera_info</cameraInfoTopicName>
        <frameName>%s</frameName>
      </plugin>
    </sensor>
  </gazebo>
%s
""" % (FWD_CAM_LINK, FWD_CAM_LINK, FWD_CAM_X, FWD_CAM_Y, FWD_CAM_Z,
       FWD_CAM_LINK, FWD_CAM_OPTICAL, CAM_END)

    content = content.replace("</robot>", cam_xml + "\n</robot>")
    write_file(XACRO_FILE, content)
    print("[OK] forward camera inserted")


def add_forward_camera_tf():
    print("\n=== 6. Adding forward camera TF ===")
    if not os.path.exists(CLOVER_LAUNCH):
        print("[ERR] clover.launch not found: " + CLOVER_LAUNCH)
        return

    content = read_file(CLOVER_LAUNCH)
    content = strip_block(content, TF_START, TF_END)
    if FWD_CAM_OPTICAL in content:
        print("[WARN] %s is already referenced in clover.launch. "
              "Remove the old transform manually." % FWD_CAM_OPTICAL)
        return

    tf_xml = TF_START + """
    <!-- Forward inspection camera optical frame -->
    <node pkg="tf2_ros" type="static_transform_publisher"
          name="front_camera_frame"
          args="%s %s %s %s base_link %s"/>
%s
""" % (FWD_CAM_X, FWD_CAM_Y, FWD_CAM_Z, FWD_CAM_RPY, FWD_CAM_OPTICAL, TF_END)

    if "</launch>" not in content:
        print("[ERR] cannot find </launch> in clover.launch")
        return

    content = content.replace("</launch>", tf_xml + "\n</launch>")
    write_file(CLOVER_LAUNCH, content)
    print("[OK] static TF base_link -> %s added" % FWD_CAM_OPTICAL)


def main():
    print("=== Clover setup: map, textures, world, models, cameras ===")
    generate_aruco_map()
    generate_aruco_textures()
    generate_world()
    install_models()
    add_forward_camera()
    add_forward_camera_tf()

    print("\n=== DONE ===")
    print("Now run:")
    print("  cd ~/catkin_ws")
    print("  catkin_make")
    print("  source devel/setup.bash")
    print("  rm -rf ~/.gazebo/paging")
    print("  roslaunch clover_simulation simulator.launch")


if __name__ == "__main__":
    main()
