"""Launch the Go2 RL controller.

The deployment target is selected by `real_robot` in the config, exactly like
the SDK2 version:
  real_robot: true  -> DDS domain 0 on `network_interface`
  real_robot: false -> DDS domain `sim_domain_id` on lo (unitree_mujoco)

The domain / interface are passed to the node as ROS_DOMAIN_ID and
CYCLONEDDS_URI (what unitree_ros2's setup.sh / setup_local.sh export), so the
shell only needs the ROS 2 + unitree_ros2 + this workspace setup sourced.

    ros2 launch go2_deploy_ros2 go2_deploy.launch.py [config:=/path/go2.yaml]
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CYCLONEDDS_URI = (
    "<CycloneDDS><Domain><General><Interfaces>"
    '<NetworkInterface name="{iface}" priority="default" multicast="default" />'
    "</Interfaces></General></Domain></CycloneDDS>"
)


def _launch_controller(context):
    config_path = os.path.abspath(LaunchConfiguration("config").perform(context))
    with open(config_path, "r") as f:
        cfg = yaml.safe_load(f)

    real_robot = bool(cfg["real_robot"])
    if real_robot:
        iface, domain, mode = cfg["network_interface"], 0, "REAL ROBOT"
    else:
        iface, domain, mode = "lo", int(cfg["sim_domain_id"]), "SIMULATION"

    return [
        LogInfo(
            msg=f"Mode: {mode} (DDS domain {domain}, interface {iface})"
            + (" [DRYRUN]" if cfg.get("dryrun", False) else "")
        ),
        Node(
            package="go2_deploy_ros2",
            executable="go2_deploy_ros2",
            name="go2_deploy",
            output="screen",
            emulate_tty=True,
            parameters=[{"config_path": config_path}],
            additional_env={
                "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
                "ROS_DOMAIN_ID": str(domain),
                "CYCLONEDDS_URI": CYCLONEDDS_URI.format(iface=iface),
            },
            # leave time for the 3 s shutdown damping before escalating
            sigterm_timeout="10",
        ),
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("go2_deploy_ros2"), "config", "go2.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=default_config,
                description="Path to go2.yaml",
            ),
            OpaqueFunction(function=_launch_controller),
        ]
    )
