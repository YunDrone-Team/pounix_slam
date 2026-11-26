from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config = str(Path(get_package_share_directory('point_lio')) / 'config' / 'mid360.yaml')
    aligned_imu = '/livox/imu_aligned'
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    nodes = [
        Node(package='point_lio', executable='sunray_alignment', output='screen', parameters=[clock]),
        Node(package='point_lio', executable='pointlio_mapping', output='screen',
             parameters=[LaunchConfiguration('config_file'), clock]),
        Node(package='point_lio', executable='ekf_odometry_node', output='screen', parameters=[clock, {
            'source_name': 'pointlio', 'imu_topic': aligned_imu, 'odom_topic': '/Odometry_loc',
            'output_topic': '/Odometry_loc_high_freq', 'output_frame_id': 'camera_init',
            'input_already_gravity_aligned': True, 'max_prediction_age_s': 0.5,
            'publish_frame_tf': False, 'publish_tilt_topic': False, 'localization_trace_enabled': False,
        }]),
    ]
    guards = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
        EmitEvent(event=Shutdown(reason='A required Point-LIO node exited'))])) for node in nodes]
    return LaunchDescription([DeclareLaunchArgument('config_file', default_value=default_config),
                              DeclareLaunchArgument('use_sim_time', default_value='false'),
                              *guards, *nodes])
