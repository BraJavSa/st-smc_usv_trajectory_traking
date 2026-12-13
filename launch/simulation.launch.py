"""Simulated USV and the super-twisting SMC running one experiment of config/experiments.yaml.

  ros2 launch st_smc_usv_trajectory_traking simulation.launch.py experiment:=T1d
Experiments: T1, T2, T3 (trajectory tracking), T1d, T2d, T3d (under an external force). The launch ends with the
experiment.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('st_smc_usv_trajectory_traking')
    topics = os.path.join(share, 'config', 'topics.yaml')
    exp = LaunchConfiguration('experiment')
    common = {'experiment': exp, 'model_file': LaunchConfiguration('model_file'),
              'experiments_file': LaunchConfiguration('experiments_file')}
    sim = Node(package='st_smc_usv_trajectory_traking', executable='usv_simulator', name='usv_simulator',
               output='screen', parameters=[topics, common])
    ctrl = Node(package='st_smc_usv_trajectory_traking', executable='st_smc_controller', name='st_smc_controller',
                output='screen', parameters=[topics, common, {'controller_file': LaunchConfiguration('controller_file')}])
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='T1', description='T1, T2, T3, T1d, T2d or T3d'),
        DeclareLaunchArgument('model_file', default_value='', description='empty: config/model_parameters.yaml'),
        DeclareLaunchArgument('controller_file', default_value='', description='empty: config/controller.yaml'),
        DeclareLaunchArgument('experiments_file', default_value='', description='empty: config/experiments.yaml'),
        sim, ctrl,
        RegisterEventHandler(OnProcessExit(target_action=ctrl, on_exit=[EmitEvent(event=Shutdown())])),
    ])
