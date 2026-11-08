# 開模擬：官方 turtlebot3_manipulation 的 Gazebo（車 + 手臂 + ros2_control）+ 我們的場地和空拍相機
# 不用 colcon build：ros2 launch ~/sim/launch/sim.launch.py
# 先決條件：turtlebot3_manipulation.urdf.xacro 已經加了 overhead_sim_addon（見 模擬說明.md）
#
# 開起來之後的話題（名字跟實車一樣，原本的程式不用改）：
#   /overhead/image_raw        空拍畫面（代替 iPad）            → overhead_pose
#   /usb_cam/depth/image_raw   車上深度（代替 DA3，32FC1）      → a_n_c 要加 -p depth_topic:=/usb_cam/depth/image_raw
#   /usb_cam/camera_info       車上相機內參                     → a_n_c
#   /cmd_vel                   官方 diff_drive_controller 吃這個
#   /odom、TF odom→base_footprint   輪子里程計（模擬才有）
#   /sim/ground_truth          車子真正的位置（base_footprint），拿來對答案
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    world = os.path.join(SIM, 'worlds', 'overhead_field.world')
    official = PathJoinSubstitution(
        [FindPackageShare('turtlebot3_manipulation_bringup'), 'launch', 'gazebo.launch.py'])
    return LaunchDescription([
        # 車子出生的位置（世界座標 = 場地座標，原點在空拍相機正下方）
        DeclareLaunchArgument('x_pose', default_value='-1.1'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([official]),
            launch_arguments={
                'world': world,
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
                'z_pose': '0.01',
                'yaw': LaunchConfiguration('yaw'),
            }.items()),
    ])
