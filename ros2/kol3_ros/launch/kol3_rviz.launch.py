"""MK2 modeli RViz'de: robot_state_publisher + eklem_yayinci (kaydırıcılar rqt_reconfigure'da) + RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def generate_launch_description():
    paylasim = get_package_share_directory("kol3_ros")
    urdf_yolu = PathJoinSubstitution([paylasim, "urdf", LaunchConfiguration("urdf")])
    urdf = ParameterValue(Command(["cat ", urdf_yolu]), value_type=str)
    arayuz = LaunchConfiguration("arayuz")
    return LaunchDescription([
        DeclareLaunchArgument("eklem_yayinci", default_value="true"),
        DeclareLaunchArgument("arayuz", default_value="true"),
        DeclareLaunchArgument("urdf", default_value="kol3.urdf"),
        DeclareLaunchArgument("sabit_cerceve", default_value="base_link"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="kol3_ros", executable="eklem_yayinci", output="screen",
             condition=IfCondition(LaunchConfiguration("eklem_yayinci"))),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(arayuz),
             arguments=["-d", os.path.join(paylasim, "rviz", "kol3.rviz"),
                        "-f", LaunchConfiguration("sabit_cerceve")]),
        Node(package="rqt_reconfigure", executable="rqt_reconfigure", condition=IfCondition(arayuz)),
    ])
