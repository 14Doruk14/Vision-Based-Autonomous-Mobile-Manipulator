"""Adım 4d: rover görevi tek komutla: Gazebo + RViz + hedef bulucu + yaklaşma (C++) + kol görevi."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    klasor = os.path.join(get_package_share_directory("kol3_ros"), "launch")

    def ekle(dosya, ayarlar):
        """Başka bir launch dosyasını verilen ayarlarla bu dosyaya kat."""
        kaynak = PythonLaunchDescriptionSource(os.path.join(klasor, dosya))
        return IncludeLaunchDescription(kaynak, launch_arguments=ayarlar.items())

    arayuz = LaunchConfiguration("arayuz")
    return LaunchDescription([
        DeclareLaunchArgument("arayuz", default_value="true"),   # false: Gazebo/RViz/rqt penceresiz (test)
        ekle("rover_gazebo.launch.py", {"arayuz": arayuz}),
        ekle("kol3_rviz.launch.py", {"eklem_yayinci": "false", "arayuz": arayuz,
                                     "urdf": "kol3_rover.urdf", "sabit_cerceve": "odom"}),
        Node(package="kol3_ros", executable="hedef_bulucu", output="screen"),
        Node(package="kol3_ros", executable="odom_tf"),
        Node(package="kol3_cpp", executable="yaklasma", output="screen"),
        Node(package="kol3_ros", executable="rover_gorev_dugumu", output="screen"),
        
    ])