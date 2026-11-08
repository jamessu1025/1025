#!/usr/bin/env python3
# 產生模擬用的場地和模型（Gazebo Classic，給 turtlebot3_manipulation 的 gazebo.launch.py 用）
#   worlds/overhead_field_fixed.world：固定的空拍相機（代替 iPad），朝正下方
#   worlds/overhead_field_tello.world：一台 Tello 大小的空拍機懸停在場地上方，相機朝下
#   models/aruco_10 ~ aruco_13：地上四個角的 ArUco（跟 aruco_print.pdf 一樣，DICT_6X6_250，黑框 9 cm）
#   models/aruco_marker：車頂的 ArUco ID 1（overhead_sim_addon.urdf.xacro 用）
# 要改障礙物、角標記位置、相機高度就改下面的表，再跑：python3 scripts/make_world.py（要有 opencv）
import os

import cv2

boxes = [  # (名字, x, y, 長, 寬, 高, 顏色 RGBA)；紅色 = 障礙物，之後從空拍畫面用顏色找出來
    ("box_a",  0.00,  0.25, 0.30, 0.30, 0.15, "1 0.1 0.1 1"),
    ("box_b",  0.80, -0.35, 0.20, 0.40, 0.15, "1 0.1 0.1 1"),
    ("box_c", -0.55, -0.45, 0.25, 0.15, 0.15, "1 0.1 0.1 1"),
    ("pillar", 0.80,  0.50, 0.12, 0.12, 0.25, "1 0.1 0.1 1"),
]
walls = [  # 場地圍牆 3.0 x 1.8 m
    ("wall_n",  0.0,   0.92, 3.04, 0.04, 0.15, "0.9 0.9 0.3 1"),
    ("wall_s",  0.0,  -0.92, 3.04, 0.04, 0.15, "0.9 0.9 0.3 1"),
    ("wall_e",  1.52,  0.0,  0.04, 1.80, 0.15, "0.9 0.9 0.3 1"),
    ("wall_w", -1.52,  0.0,  0.04, 1.80, 0.15, "0.9 0.9 0.3 1"),
]
# 地上四個角標記的中心 (x, y)，依序 ID 10, 11, 12, 13 → 就是 overhead_pose 的 corner_xy
corners = [(10, -1.30, -0.70), (11, 1.30, -0.70), (12, -1.30, 0.70), (13, 1.30, 0.70)]
corner_size = 0.09   # 角標記黑框邊長 (m)，跟印出來的一樣
car_marker_size = 0.06
fixed_cam_height = 2.5  # 固定相機高度 (m)：寬 1280、水平視角 1.2 rad → 拍到 3.42 x 1.92 m
tello_height = 2.3      # Tello 懸停高度 (m)：960x720、水平視角 1.225 rad → 拍到 3.23 x 2.42 m

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # 套件根目錄
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)

# 一片正方形薄片（邊長 1 m，用 scale 縮），貼圖上方 = 薄片的 +y
DAE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_images><image id="tex"><init_from>{png}</init_from></image></library_images>
  <library_effects><effect id="fx"><profile_COMMON>
    <newparam sid="surf"><surface type="2D"><init_from>tex</init_from></surface></newparam>
    <newparam sid="samp"><sampler2D><source>surf</source><minfilter>NEAREST</minfilter><magfilter>NEAREST</magfilter></sampler2D></newparam>
    <technique sid="common"><lambert><emission><color>0.3 0.3 0.3 1</color></emission>
      <diffuse><texture texture="samp" texcoord="UV"/></diffuse></lambert></technique>
  </profile_COMMON></effect></library_effects>
  <library_materials><material id="mat"><instance_effect url="#fx"/></material></library_materials>
  <library_geometries><geometry id="g"><mesh>
    <source id="pos"><float_array id="pa" count="12">-0.5 -0.5 0  0.5 -0.5 0  0.5 0.5 0  -0.5 0.5 0</float_array>
      <technique_common><accessor source="#pa" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="nrm"><float_array id="na" count="3">0 0 1</float_array>
      <technique_common><accessor source="#na" count="1" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="uv"><float_array id="ua" count="8">0 0  1 0  1 1  0 1</float_array>
      <technique_common><accessor source="#ua" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
    <vertices id="v"><input semantic="POSITION" source="#pos"/></vertices>
    <triangles material="m" count="2">
      <input semantic="VERTEX" source="#v" offset="0"/><input semantic="NORMAL" source="#nrm" offset="1"/>
      <input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>
      <p>0 0 0  1 0 1  2 0 2   0 0 0  2 0 2  3 0 3</p>
    </triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="s"><node id="n"><instance_geometry url="#g"><bind_material><technique_common>
    <instance_material symbol="m" target="#mat"><bind_vertex_input semantic="UV" input_semantic="TEXCOORD" input_set="0"/></instance_material>
  </technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
"""


def write_marker_mesh(marker_id, mesh_dir):
    """標記圖（8 格標記 + 外圍 1 格白邊 = 10 格）和貼圖薄片。回傳含白邊的邊長比例 10/8"""
    os.makedirs(mesh_dir, exist_ok=True)
    cell = 40
    img = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(DICT, marker_id, 8 * cell),
                             cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)
    png = f"aruco_{marker_id}.png"
    cv2.imwrite(os.path.join(mesh_dir, png), img)
    with open(os.path.join(mesh_dir, f"aruco_{marker_id}.dae"), "w") as f:
        f.write(DAE.format(png=png))
    return 10 / 8


def write_model(name, sdf_body, desc):
    d = os.path.join(HERE, "models", name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "model.config"), "w") as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version>'
                f'<sdf version="1.6">model.sdf</sdf><description>{desc}</description></model>\n')
    with open(os.path.join(d, "model.sdf"), "w") as f:
        f.write(f'<?xml version="1.0"?>\n<sdf version="1.6">\n{sdf_body}</sdf>\n')


# ---- 車頂標記 ID 1（給 URDF 用，只要貼圖）----
write_marker_mesh(1, os.path.join(HERE, "models", "aruco_marker", "meshes"))

# ---- 地上角標記 ----
for mid, _, _ in corners:
    k = write_marker_mesh(mid, os.path.join(HERE, "models", f"aruco_{mid}", "meshes"))
    s = corner_size * k
    write_model(f"aruco_{mid}", f"""  <model name="aruco_{mid}"><static>true</static>
    <link name="l"><visual name="v"><pose>0 0 0.001 0 0 0</pose>
      <geometry><mesh><uri>model://aruco_{mid}/meshes/aruco_{mid}.dae</uri><scale>{s} {s} 1</scale></mesh></geometry>
    </visual></link></model>
""", f"地上角標記 ArUco DICT_6X6_250 ID {mid}，黑框 {corner_size * 100:.0f} cm")

# ---- Tello ----
# 尺寸 98 x 92.5 x 41 mm、80 g（DJI 官方規格）。相機 960x720，官方視角 82.6°（對角線）
# → 水平視角 = 2·atan(tan(41.3°) × 4/5) = 1.225 rad → fx = 480 / tan(0.6127) = 683
# 注意：真的 Tello 相機朝正前方，要往下拍得加反射鏡（市售夾式鏡片），畫面會左右或上下顛倒，要用 cv::flip 翻回來
# 這裡直接把相機朝下，等於假設已經加了鏡子並翻好畫面
# 控制：/tello/cmd_vel（linear.x/y = 前後左右速度，angular.z = 轉向）；關掉重力，所以會停在出生的高度
guards = "".join(
    f"""      <visual name="guard{i}"><pose>{x} {y} 0.012 0 0 0</pose>
        <geometry><cylinder><radius>0.035</radius><length>0.004</length></cylinder></geometry>
        <material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material></visual>
""" for i, (x, y) in enumerate([(0.06, 0.06), (0.06, -0.06), (-0.06, 0.06), (-0.06, -0.06)]))
write_model("tello", f"""  <model name="tello">
    <link name="base_link">
      <gravity>false</gravity>
      <inertial><mass>0.08</mass>
        <inertia><ixx>6.8e-5</ixx><iyy>7.5e-5</iyy><izz>1.2e-4</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="c"><geometry><box><size>0.098 0.0925 0.041</size></box></geometry></collision>
      <visual name="body"><geometry><box><size>0.098 0.0925 0.041</size></box></geometry>
        <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>
{guards}      <visual name="lens"><pose>0.045 0 -0.01 0 0 0</pose><geometry><sphere><radius>0.006</radius></sphere></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
      <!-- 相機朝下：pitch 90°。畫面上方 = 機頭方向 -->
      <sensor name="cam" type="camera">
        <pose>0.045 0 -0.021 0 1.5708 0</pose>
        <update_rate>30</update_rate>
        <camera>
          <horizontal_fov>1.225</horizontal_fov>
          <image><width>960</width><height>720</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.007</stddev></noise>
        </camera>
        <plugin name="tello_cam_driver" filename="libgazebo_ros_camera.so">
          <ros><namespace>/</namespace></ros>
          <camera_name>overhead</camera_name>
          <frame_name>tello_camera</frame_name>
        </plugin>
      </sensor>
    </link>
    <plugin name="tello_move" filename="libgazebo_ros_planar_move.so">
      <ros><namespace>/tello</namespace></ros>
      <update_rate>50</update_rate>
      <publish_rate>20</publish_rate>
      <publish_odom>true</publish_odom>
      <publish_odom_tf>false</publish_odom_tf>
      <odometry_frame>world</odometry_frame>
      <robot_base_frame>tello</robot_base_frame>
    </plugin>
  </model>
""", "Tello 大小的空拍機（98x92.5x41 mm、80 g），相機朝下 960x720，吃 /tello/cmd_vel")


# ---- 場地 ----
def box(n, x, y, a, b, h, c):
    g = f"<geometry><box><size>{a} {b} {h}</size></box></geometry>"
    return f"""    <model name="{n}"><static>true</static><pose>{x} {y} {h/2} 0 0 0</pose>
      <link name="l"><collision name="c">{g}</collision>
        <visual name="v">{g}<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual></link></model>
"""


objs = "".join(box(*o) for o in boxes + walls)
objs += "".join(f"    <include><uri>model://aruco_{m}</uri><name>aruco_{m}</name><pose>{x} {y} 0 0 0 0</pose></include>\n"
                for m, x, y in corners)
corner_param = ", ".join(f"{x},{y}" for _, x, y in corners)

FIXED_CAM = f"""    <!-- 固定空拍相機（代替 iPad）：{fixed_cam_height} m 高、朝正下方。
         姿態 (0, 90°, 90°)：Gazebo 相機看自己的 +x、畫面上方是自己的 +z；
         先 pitch 90° 讓它朝下，再 yaw 90° 讓畫面右 = 世界 +x、畫面上 = 世界 +y
         內參：寬 1280、水平視角 1.2 rad → fx = 640 / tan(0.6) = 935.5，cx = 640，cy = 360
         發布 /overhead/image_raw、/overhead/camera_info -->
    <model name="overhead_cam"><static>true</static><pose>0 0 {fixed_cam_height} 0 1.5708 1.5708</pose>
      <link name="l">
        <sensor name="cam" type="camera">
          <update_rate>15</update_rate>
          <camera>
            <horizontal_fov>1.2</horizontal_fov>
            <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>10</far></clip>
          </camera>
          <plugin name="overhead_driver" filename="libgazebo_ros_camera.so">
            <ros><namespace>/</namespace></ros>
            <camera_name>overhead</camera_name>
            <frame_name>overhead_cam</frame_name>
          </plugin>
        </sensor>
      </link></model>
"""
TELLO = f"""    <!-- Tello 空拍機：懸停在 (0, 0, {tello_height})，機頭朝 +y（yaw 90°）→ 畫面上方 = 世界 +y、畫面右 = 世界 +x
         飛機會動，所以不能用固定相機模式，要用地上四個角標記，每一幀重新算相機位置
         內參：fx = fy = 683，cx = 480，cy = 360
         發布 /overhead/image_raw（跟固定相機同一個話題，overhead_pose 不用改）-->
    <include><uri>model://tello</uri><name>tello</name><pose>0 0 {tello_height} 0 0 1.5708</pose></include>
"""


def world(name, cam_block, note):
    return f"""<?xml version="1.0"?>
<!-- 空拍定位 + 避障 的模擬場地（Gazebo Classic 11）：{note}
     場地座標 = Gazebo 世界座標：原點在場地中央，x 往畫面右、y 往畫面上，可以直接跟 /sim/ground_truth 比
     地上四個角標記 ID 10~13 的中心：corner_xy:="[{corner_param}]"
     這個檔是 scripts/make_world.py 產生的，要改就改那邊再跑一次 -->
<sdf version="1.6">
  <world name="{name}">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor><real_time_update_rate>1000</real_time_update_rate></physics>

{cam_block}
{objs}  </world>
</sdf>
"""


for fname, blk, note in [("overhead_field_fixed.world", FIXED_CAM, "固定空拍相機"),
                         ("overhead_field_tello.world", TELLO, "Tello 空拍機")]:
    with open(os.path.join(HERE, "worlds", fname), "w") as f:
        f.write(world("overhead_field", blk, note))
    print("寫好 worlds/" + fname)
print("corner_xy:=\"[" + corner_param + "]\"")
