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

    return LaunchDescription([
        DeclareLaunchArgument("arayuz", default_value="true"),   # false: RViz/rqt açılmaz (test için)
        # gazebo:=false -> Gazebo penceresiz çalışır (WSL'de daha hafif); görev aynı şekilde işler
        DeclareLaunchArgument("gazebo", default_value="true"),
        ekle("kol3_gazebo.launch.py", {"dunya": "kol_dunya_10c.sdf", "arayuz": LaunchConfiguration("gazebo")}),
        ekle("kol3_rviz.launch.py", {"eklem_yayinci": "false", "arayuz": LaunchConfiguration("arayuz")}),
        Node(package="kol3_ros", executable="gorev_dugumu", output="screen"),
    ])