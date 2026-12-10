"""MK2 modeli RViz'de: robot_state_publisher + eklem_yayinci (kaydırıcılar rqt_reconfigure'da) + RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    paylasim = get_package_share_directory("kol3_ros")
    with open(os.path.join(paylasim, "urdf", "kol3.urdf"), encoding="utf-8") as f:
        urdf = f.read()
    arayuz = LaunchConfiguration("arayuz")
    return LaunchDescription([
        DeclareLaunchArgument("eklem_yayinci", default_value="true"),
        DeclareLaunchArgument("arayuz", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="kol3_ros", executable="eklem_yayinci", output="screen",
             condition=IfCondition(LaunchConfiguration("eklem_yayinci"))),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(arayuz),
             arguments=["-d", os.path.join(paylasim, "rviz", "kol3.rviz")]),
        Node(package="rqt_reconfigure", executable="rqt_reconfigure", condition=IfCondition(arayuz)),
    ])
