import os

import yaml
from ament_index_python.packages import get_package_share_directory

_config_dir = os.path.join(get_package_share_directory('go2_deploy_bringup'), 'config')

with open(os.path.join(_config_dir, 'launch_params.yaml')) as f:
    launch_params = yaml.safe_load(f)

node_params = os.path.join(_config_dir, 'node_params.yaml')

_CYCLONEDDS_URI = (
    '<CycloneDDS><Domain><General><Interfaces>'
    '<NetworkInterface name="{iface}" priority="default" multicast="default" />'
    '</Interfaces></General></Domain></CycloneDDS>'
)


def dds_env(real_robot):
    """DDS settings that unitree_ros2's setup.sh / setup_local.sh would export.

    real_robot: True  -> domain 0 on launch_params['network_interface']
    real_robot: False -> domain launch_params['sim_domain_id'] on lo (unitree_mujoco)
    """
    if real_robot:
        domain, iface = 0, launch_params['network_interface']
    else:
        domain, iface = int(launch_params['sim_domain_id']), 'lo'
    env = {
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'ROS_DOMAIN_ID': str(domain),
        'CYCLONEDDS_URI': _CYCLONEDDS_URI.format(iface=iface),
    }
    return env, f'DDS domain {domain}, interface {iface}'
