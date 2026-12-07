from typing import Any

from bringup.launch_utils import bringup_share, load_frames
from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context: LaunchContext, *args: Any, **kwargs: Any) -> list[LaunchDescriptionEntity]:
    frames = load_frames()
    course = LaunchConfiguration("course").perform(context)
    share = bringup_share()

    occupancy_grid_simulator_node = Node(
        package="occupancy_grid_simulator",
        executable="occupancy_grid_simulator",
        name="occupancy_grid_simulator",
        output="screen",
        parameters=[
            {"map_file_path": f"{share}/courses/{course}/map.json"},
            {"map_frame_id": frames["map_frame"]},
            {"base_frame_id": frames["base_frame"]},
            # no ground truth source on the real robot, so treat its odometry estimate as ground truth
            {"ground_truth_base_frame_id": frames["base_frame"]},
        ],
        remappings=[
            ("occupancy_grid", "occupancy_grid/raw"),
        ],
    )

    return [occupancy_grid_simulator_node]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("course", default_value="default"),
            OpaqueFunction(function=launch_setup),
        ]
    )
