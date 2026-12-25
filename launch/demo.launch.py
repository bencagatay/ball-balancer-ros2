"""Starts everything: Gazebo, ROS-Gazebo bridge, vision and controller."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD = os.path.join(get_package_share_directory("ball_balancer"), "worlds", "balancer.sdf")
# "[" : Gazebo -> ROS,  "]" : ROS -> Gazebo
TOPICS = [
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
    "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/ball/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
    "/plate/roll@std_msgs/msg/Float64]gz.msgs.Double",
    "/plate/pitch@std_msgs/msg/Float64]gz.msgs.Double",
    "/camera/annotated@sensor_msgs/msg/Image]gz.msgs.Image",
    "/world/balancer/set_pose@ros_gz_interfaces/srv/SetEntityPose",
    "/world/balancer/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench",
]


def generate_launch_description():
    sim_time = {"use_sim_time": True}
    # Controller gains can be changed from the command line: kp:=9.0 ki:=3.0 kd:=5.4
    default_gains = {"kp": "9.0", "ki": "3.0", "kd": "5.4"}
    gains = {n: ParameterValue(LaunchConfiguration(n), value_type=float) for n in default_gains}
    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value="", description='extra, e.g. "-s"'),
        *[DeclareLaunchArgument(n, default_value=v) for n, v in default_gains.items()],
        ExecuteProcess(cmd=["gz sim -r ", LaunchConfiguration("gz_args"), " ", WORLD],
                       shell=True, output="log", on_exit=Shutdown()),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=TOPICS,
             remappings=[("/world/balancer/wrench", "/ball/push")], output="log"),
        Node(package="ball_balancer", executable="vision", parameters=[sim_time]),
        Node(package="ball_balancer", executable="controller", parameters=[sim_time, gains], output="screen"),
    ])
