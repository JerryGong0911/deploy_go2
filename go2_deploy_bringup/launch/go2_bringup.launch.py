"""Launch the Go2 RL controller.

Everything comes from go2_deploy_bringup/config:
  launch_params.yaml : real_robot / sim, network interface, dryrun, depth
                       camera, log levels
  node_params.yaml   : go2_deploy and realsense_depth node parameters

    ros2 launch go2_deploy_bringup go2_bringup.launch.py

The DDS domain / interface are passed to the node as ROS_DOMAIN_ID and
CYCLONEDDS_URI, so the shell only needs ROS 2 + unitree_ros2 + this workspace
sourced.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory

sys.path.append(os.path.join(get_package_share_directory('go2_deploy_bringup'), 'launch'))


def generate_launch_description():

    from common import dds_env, launch_params, node_params
    from launch import LaunchDescription
    from launch.actions import LogInfo, Shutdown
    from launch_ros.actions import Node

    real_robot = bool(launch_params['real_robot'])
    dryrun = bool(launch_params['dryrun'])
    env, dds_desc = dds_env(real_robot)

    go2_deploy_node = Node(
        package='go2_deploy',
        executable='go2_deploy_node',
        name='go2_deploy',
        output='both',
        emulate_tty=True,
        parameters=[node_params, {'real_robot': real_robot, 'dryrun': dryrun}],
        additional_env=env,
        arguments=['--ros-args', '--log-level',
                   'go2_deploy:=' + str(launch_params['deploy_log_level'])],
        # leave time for the 3 s shutdown damping before escalating
        sigterm_timeout='10',
        on_exit=Shutdown(),
    )

    mode = 'REAL ROBOT' if real_robot else 'SIMULATION'
    actions = [
        LogInfo(msg=f'Mode: {mode} ({dds_desc})' + (' [DRYRUN]' if dryrun else '')),
        go2_deploy_node,
    ]

    if launch_params['depth_camera']:
        if real_robot:
            # Same DDS settings as the controller so a future depth consumer
            # can see the topic. No on_exit=Shutdown: the controller does not
            # use the depth yet, a camera failure must not stop it.
            actions.append(Node(
                package='go2_depth_camera',
                executable='realsense_depth_node',
                name='realsense_depth',
                output='both',
                emulate_tty=True,
                parameters=[node_params],
                additional_env=env,
                arguments=['--ros-args', '--log-level',
                           'realsense_depth:=' + str(launch_params['depth_log_level'])],
            ))
        else:
            actions.append(LogInfo(
                msg='depth_camera: the MuJoCo depth camera is not implemented yet, skipped'))

    return LaunchDescription(actions)
