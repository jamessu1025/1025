# 開模擬：官方 turtlebot3_manipulation 的 Gazebo（車 + 手臂 + ros2_control）+ 我們的場地和空拍相機
# 執行：
#   ros2 launch overhead_sim sim.launch.py                    固定空拍相機（代替 iPad）
#   ros2 launch overhead_sim sim.launch.py overhead:=tello    Tello 空拍機
# 先決條件：turtlebot3_manipulation.urdf.xacro 已經加了 overhead_sim_addon（見 doc/模擬說明.md）
#
# 開起來之後的話題（名字跟實車一樣，原本的程式不用改）：
#   /overhead/image_raw        空拍畫面（固定相機或 Tello，兩個都發這個名字） → overhead_pose
#   /usb_cam/depth/image_raw   車上深度（代替 DA3，32FC1）      → a_n_c 要加 -p depth_topic:=/usb_cam/depth/image_raw
#   /usb_cam/camera_info       車上相機內參                     → a_n_c
#   /cmd_vel                   車子（官方 diff_drive_controller）
#   /tello/cmd_vel、/tello/odom   Tello（只有 overhead:=tello 才有）
#   /odom、TF odom→base_footprint   車子的輪子里程計（模擬才有）
#   /sim/ground_truth          車子真正的位置（base_footprint），拿來對答案
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('overhead_sim')
    # 'fixed' → worlds/overhead_field_fixed.world，'tello' → worlds/overhead_field_tello.world
    world = PathJoinSubstitution(
        [share, 'worlds', ['overhead_field_', LaunchConfiguration('overhead'), '.world']])
    official = PathJoinSubstitution(
        [FindPackageShare('turtlebot3_manipulation_bringup'), 'launch', 'gazebo.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('overhead', default_value='fixed', description='fixed 或 tello'),
        # 車子出生的位置（世界座標 = 場地座標，原點在場地中央）
        DeclareLaunchArgument('x_pose', default_value='-1.1'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        # 讓 Gazebo 找得到 model://aruco_10、model://tello
        SetEnvironmentVariable('GAZEBO_MODEL_PATH',
                               os.path.join(share, 'models') + os.pathsep + os.environ.get('GAZEBO_MODEL_PATH', '')),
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
