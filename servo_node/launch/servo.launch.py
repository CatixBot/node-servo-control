from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _start(context):
    config = Path(get_package_share_directory('servo_node')) / 'config/servos.yaml'
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    overlay = LaunchConfiguration('config').perform(context)
    if not overlay and calibration_file and Path(calibration_file).is_file():
        overlay = calibration_file
    parameters = [str(config)]
    if overlay:
        parameters.append(overlay)
    return [Node(package='servo_node', executable='ServoNode', parameters=[
        *parameters,
        {'backend': LaunchConfiguration('backend'), 'use_sim_time': False,
         'calibration_file': ParameterValue(calibration_file, value_type=str)},
    ], output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='',
                              description='Additional servo parameter file.'),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description='File for saving and restoring hardware calibration.'),
        DeclareLaunchArgument('backend', default_value='simulation', choices=['simulation', 'hardware']),
        OpaqueFunction(function=_start),
    ])
