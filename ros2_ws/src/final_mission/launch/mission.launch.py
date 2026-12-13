"""Integrated mission (R6): start Isaac Sim first (sim/mission_scene.py), then
   ros2 launch final_mission mission.launch.py trial_id:=I-01
No further commands are needed: the mission manager enables driving once camera, arm and LED service are up."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = {"use_sim_time": True}
    trial = LaunchConfiguration("trial_id")
    return LaunchDescription([
        DeclareLaunchArgument("trial_id", default_value="I-00"),
        DeclareLaunchArgument("grasp_inset", default_value="0.02"),  # 0.0 = deliberate grasp-failure test (I-05)
        Node(package="final_mission", executable="line_follower", parameters=[sim], output="screen"),
        Node(package="final_mission", executable="so101_waypoints",
             parameters=[sim, {"grasp_inset": ParameterValue(LaunchConfiguration("grasp_inset"), value_type=float)}], output="screen"),
        Node(package="final_mission", executable="mission_manager", parameters=[sim], output="screen"),
        Node(package="final_mission", executable="trial_logger", parameters=[sim, {"trial_id": trial, "mode": "mission"}], output="screen"),
    ])
