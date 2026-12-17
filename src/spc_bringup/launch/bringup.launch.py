"""Stage 0 launch. Leave vendor services under manual control."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from spc_bringup.config import load_config, select_mode


def _on_exit(event, context):
    if event.returncode and not context.is_shutdown:
        raise RuntimeError(f"Shadow monitor failed (exit {event.returncode})")


def _start(context):
    config = load_config(Path(LaunchConfiguration("config").perform(context)))
    mode = select_mode(config, LaunchConfiguration("mode").perform(context))
    if mode == "vendor":
        return [LogInfo(msg="Vendor mode: no SPC nodes started. Vendor services unchanged.")]
    return [Node(
        package="spc_bringup", executable="shadow_monitor", output="screen",
        additional_env={
            "ROS_DOMAIN_ID": str(config["system"]["ros_domain_id"]),
            "RMW_IMPLEMENTATION": config["system"]["rmw_implementation"],
        },
        on_exit=_on_exit,
    )]


def generate_launch_description():
    share = Path(get_package_share_directory("spc_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config/spc_params.yaml")),
        DeclareLaunchArgument("mode", default_value="", description="Override system.mode"),
        OpaqueFunction(function=_start),
    ])
