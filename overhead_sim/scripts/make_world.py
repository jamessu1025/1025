#!/usr/bin/env python3
# 產生 worlds/overhead_field.world（Gazebo Classic，給 turtlebot3_manipulation 的 gazebo.launch.py 用）。要改障礙物位置、大小就改下面的表，再跑：python3 scripts/make_world.py
import os

boxes = [  # (名字, x, y, 長, 寬, 高, 顏色 RGBA)；紅色 = 障礙物，之後從空拍畫面用顏色找出來
    ("box_a",  0.00,  0.25, 0.30, 0.30, 0.15, "1 0.1 0.1 1"),
    ("box_b",  0.80, -0.35, 0.20, 0.40, 0.15, "1 0.1 0.1 1"),
    ("box_c", -0.55, -0.45, 0.25, 0.15, 0.15, "1 0.1 0.1 1"),
    ("pillar", 0.80,  0.50, 0.12, 0.12, 0.25, "1 0.1 0.1 1"),
]
walls = [  # 場地圍牆 3.0 x 1.8 m（空拍相機 2.5 m 高看得到 3.42 x 1.92 m）
    ("wall_n",  0.0,   0.92, 3.04, 0.04, 0.15, "0.9 0.9 0.3 1"),
    ("wall_s",  0.0,  -0.92, 3.04, 0.04, 0.15, "0.9 0.9 0.3 1"),
    ("wall_e",  1.52,  0.0,  0.04, 1.80, 0.15, "0.9 0.9 0.3 1"),
    ("wall_w", -1.52,  0.0,  0.04, 1.80, 0.15, "0.9 0.9 0.3 1"),
]
cam_height = 2.5  # 空拍相機高度 (m)。Waffle Pi 加手臂比較大，場地要比 2 m 能拍到的大一點


def box(n, x, y, a, b, h, c):
    g = f"<geometry><box><size>{a} {b} {h}</size></box></geometry>"
    return f"""    <model name="{n}"><static>true</static><pose>{x} {y} {h/2} 0 0 0</pose>
      <link name="l"><collision name="c">{g}</collision>
        <visual name="v">{g}<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual></link></model>
"""


objs = "".join(box(*o) for o in boxes + walls)
world = f"""<?xml version="1.0"?>
<!-- 空拍定位 + 避障 的模擬場地（Gazebo Classic 11）
     場地座標 = Gazebo 世界座標：原點在空拍相機正下方，x 往畫面右、y 往畫面上
     → 跟 overhead_pose 的「固定相機模式」(cam_height:={cam_height}) 定義一樣，可以直接跟 /sim/ground_truth 比
     這個檔是 make_world.py 產生的，要改障礙物就改那邊再跑一次 -->
<sdf version="1.6">
  <world name="overhead_field">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor><real_time_update_rate>1000</real_time_update_rate></physics>

    <!-- 空拍相機（代替 iPad）：{cam_height} m 高、朝正下方。
         姿態 (0, 90°, 90°)：Gazebo 相機看自己的 +x、畫面上方是自己的 +z；
         先 pitch 90° 讓它朝下，再 yaw 90° 讓畫面右 = 世界 +x、畫面上 = 世界 +y
         內參：寬 1280、水平視角 1.2 rad → fx = 640 / tan(0.6) = 935.5，cx = 640，cy = 360
         發布 /overhead/image_raw、/overhead/camera_info -->
    <model name="overhead_cam"><static>true</static><pose>0 0 {cam_height} 0 1.5708 1.5708</pose>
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

{objs}  </world>
</sdf>
"""
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # 套件根目錄
with open(os.path.join(here, "worlds", "overhead_field.world"), "w") as f:
    f.write(world)
print("寫好 worlds/overhead_field.world")
