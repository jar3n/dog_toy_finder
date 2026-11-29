"""Launch the occupancy mapper."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

NODE = "/workspace/software/ros2_ws/src/dog_toy_finder_mapping/dog_toy_finder_mapping/occupancy_mapper.py"


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("resolution", default_value="0.05"),
        DeclareLaunchArgument("width", default_value="200"),
        DeclareLaunchArgument("height", default_value="200"),
        DeclareLaunchArgument("origin_x", default_value="-5.0"),
        DeclareLaunchArgument("origin_y", default_value="-5.0"),
        DeclareLaunchArgument("obstacle_range", default_value="0.17"),
        DeclareLaunchArgument("publish_period", default_value="1.0"),
        DeclareLaunchArgument("ir_topic", default_value="/ir_obstacle/detected"),
        DeclareLaunchArgument("use_vision", default_value="true"),
        DeclareLaunchArgument("map_file", default_value="data/maps/occupancy_map.npz"),
        DeclareLaunchArgument("save_period", default_value="10.0"),
        DeclareLaunchArgument("load_on_start", default_value="true"),
        DeclareLaunchArgument("reset_map", default_value="false"),
        DeclareLaunchArgument("vision_obstacle_range", default_value="0.8"),
        DeclareLaunchArgument("vision_timeout", default_value="5.0"),
        DeclareLaunchArgument("use_depth_map", default_value="true"),
        DeclareLaunchArgument("depth_map_pose_tolerance", default_value="0.30"),
        DeclareLaunchArgument("depth_map_occupied_radius", default_value="0"),
        DeclareLaunchArgument("depth_map_min_range", default_value="0.12"),
        DeclareLaunchArgument("pose_history", default_value="512"),
        DeclareLaunchArgument("toy_forward_distance", default_value="0.6"),
        DeclareLaunchArgument("toy_max_distance", default_value="5.0"),
        DeclareLaunchArgument("toy_merge_radius", default_value="0.15"),
        DeclareLaunchArgument("toy_occupancy_radius", default_value="1"),
        DeclareLaunchArgument("toy_max_count", default_value="500"),

        ExecuteProcess(output="screen", cmd=[
            "python3", NODE, "--ros-args",
            "-p", ["resolution:=", arg("resolution")],
            "-p", ["width:=", arg("width")],
            "-p", ["height:=", arg("height")],
            "-p", ["origin_x:=", arg("origin_x")],
            "-p", ["origin_y:=", arg("origin_y")],
            "-p", ["obstacle_range:=", arg("obstacle_range")],
            "-p", ["publish_period:=", arg("publish_period")],
            "-p", ["ir_topic:=", arg("ir_topic")],
            "-p", ["use_vision:=", arg("use_vision")],
            "-p", ["map_file:=", arg("map_file")],
            "-p", ["save_period:=", arg("save_period")],
            "-p", ["load_on_start:=", arg("load_on_start")],
            "-p", ["reset_map:=", arg("reset_map")],
            "-p", ["vision_obstacle_range:=", arg("vision_obstacle_range")],
            "-p", ["vision_timeout:=", arg("vision_timeout")],
            "-p", ["use_depth_map:=", arg("use_depth_map")],
            "-p", ["depth_map_pose_tolerance:=", arg("depth_map_pose_tolerance")],
            "-p", ["depth_map_occupied_radius:=", arg("depth_map_occupied_radius")],
            "-p", ["depth_map_min_range:=", arg("depth_map_min_range")],
            "-p", ["pose_history:=", arg("pose_history")],
            "-p", ["toy_forward_distance:=", arg("toy_forward_distance")],
            "-p", ["toy_max_distance:=", arg("toy_max_distance")],
            "-p", ["toy_merge_radius:=", arg("toy_merge_radius")],
            "-p", ["toy_occupancy_radius:=", arg("toy_occupancy_radius")],
            "-p", ["toy_max_count:=", arg("toy_max_count")]]),
    ])
