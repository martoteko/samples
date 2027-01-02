"""WMX R2 for an arm with a table, or for two arms. kind is one of the kinds of make_config.py."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


def start(context):
    kind = LaunchConfiguration("kind").perform(context)
    directory = Path(LaunchConfiguration("directory").perform(context)).resolve()
    config, parameters = str(directory / f"{kind}.yaml"), str(directory / f"{kind}.xml")
    share = Path(get_package_share_directory("wmx_r2_package"))
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/wmx_r2_manipulator.launch.py")),
        launch_arguments={"config_file": config, "wmx_param_file": parameters}.items())]
    if kind in ("table-split", "twin", "twin-free"):
        actions.append(LifecycleNode(
            package="wmx_r2_package", executable="joint_trajectory_controller", name="second_trajectory_controller",
            namespace="", parameters=[config], output="screen", emulate_tty=True))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("kind"),
        DeclareLaunchArgument("directory", default_value="config"),
        OpaqueFunction(function=start)])
