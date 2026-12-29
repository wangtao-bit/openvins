"""Xingji VIO launch file for the standalone Humble bundle."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULTS = {
    'namespace': 'xingji',
    'enabled': 'true',
    'rviz_enable': 'false',
    'config': 'x5_fc_rt',
    'config_path': '',
    'verbosity': 'INFO',
    'use_px4_imu': 'true',
    'use_stereo': 'true',
    'max_cameras': '2',
    'save_total_state': 'false',
}


def launch_nodes(context):
    share = Path(get_package_share_directory('xingji_vio'))
    override = LaunchConfiguration('config_path').perform(context)
    preset = LaunchConfiguration('config').perform(context)
    config = Path(override) if override else share / 'config' / preset / 'estimator_config.yaml'
    if not config.is_file():
        raise FileNotFoundError(f'Xingji VIO configuration missing: {config}')

    def parameter(key, kind):
        return ParameterValue(LaunchConfiguration(key), value_type=kind)

    settings = {key: parameter(key, bool)
                for key in ('use_px4_imu', 'use_stereo', 'save_total_state')}
    settings.update(config_path=str(config), ordered_stereo=True,
                    max_cameras=parameter('max_cameras', int), verbosity=parameter('verbosity', str))
    namespace = LaunchConfiguration('namespace')
    tracking = Node(package='xingji_vio', executable='xingji_node', namespace=namespace,
                    parameters=[settings], output='screen',
                    condition=IfCondition(LaunchConfiguration('enabled')))
    topics = ('trackhist', 'loop_depth_colored', 'pathimu', 'pathgt', 'points_msckf',
              'points_slam', 'points_aruco', 'loop_feats', 'points_sim')
    prefix = namespace.perform(context).strip('/')
    remaps = [(f'/xingji/{topic}', '/' + '/'.join(filter(None, (prefix, topic)))) for topic in topics]
    display = Node(package='rviz2', executable='rviz2',
                   arguments=['-d', str(share / 'launch' / 'display_ros2.rviz')],
                   remappings=remaps, condition=IfCondition(LaunchConfiguration('rviz_enable')))
    return [tracking, display]


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()]
    return LaunchDescription([*args, OpaqueFunction(function=launch_nodes)])
