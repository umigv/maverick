from typing import Any, cast

from bringup.launch_utils import MODES
from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def reject_conflicting_simulation_flags(
    context: LaunchContext, *args: Any, **kwargs: Any
) -> list[LaunchDescriptionEntity]:
    is_simulation = LaunchConfiguration("simulation").perform(context) == "true"
    use_virtual_obstacles = LaunchConfiguration("virtual_obstacles").perform(context) == "true"
    if is_simulation and use_virtual_obstacles:
        raise RuntimeError("simulation:=true and virtual_obstacles:=true cannot be used together")
    return []


def generate_launch_description() -> LaunchDescription:
    bringup_share = FindPackageShare("bringup")

    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", choices=cast(list[str], MODES)),
            DeclareLaunchArgument("simulation", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("virtual_obstacles", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("course", default_value="default"),
            OpaqueFunction(function=reject_conflicting_simulation_flags),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([bringup_share, "launch", "core.launch.py"])),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([bringup_share, "launch", "hardware.launch.py"])),
                condition=UnlessCondition(LaunchConfiguration("simulation")),
                launch_arguments=[
                    ("mode", LaunchConfiguration("mode")),
                    ("course", LaunchConfiguration("course")),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([bringup_share, "launch", "simulation.launch.py"])),
                condition=IfCondition(LaunchConfiguration("simulation")),
                launch_arguments=[
                    ("course", LaunchConfiguration("course")),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([bringup_share, "launch", "virtual_obstacles.launch.py"])
                ),
                condition=IfCondition(LaunchConfiguration("virtual_obstacles")),
                launch_arguments=[
                    ("course", LaunchConfiguration("course")),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([bringup_share, "launch", "localization.launch.py"])
                ),
                launch_arguments=[
                    ("mode", LaunchConfiguration("mode")),
                    ("course", LaunchConfiguration("course")),
                ],
            ),
        ]
    )
