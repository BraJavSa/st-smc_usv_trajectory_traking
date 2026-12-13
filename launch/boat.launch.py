"""Super-twisting SMC on a real boat (topic names in config/topics.yaml, or topics_file:=<your file>).

  ros2 launch st_smc_usv_trajectory_traking boat.launch.py experiment:=T1
  ros2 launch st_smc_usv_trajectory_traking boat.launch.py experiment:=LF      (follows topics.leader)
The thrusters stop after the duration of the experiment and the launch ends.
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
    ctrl = Node(package='st_smc_usv_trajectory_traking', executable='st_smc_controller', name='st_smc_controller',
                output='screen',
                parameters=[LaunchConfiguration('topics_file'),
                            {'experiment': LaunchConfiguration('experiment'),
                             'model_file': LaunchConfiguration('model_file'),
                             'controller_file': LaunchConfiguration('controller_file'),
                             'experiments_file': LaunchConfiguration('experiments_file')}])
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='T1', description='experiment of experiments.yaml'),
        DeclareLaunchArgument('topics_file', default_value=os.path.join(share, 'config', 'topics.yaml')),
        DeclareLaunchArgument('model_file', default_value=''),
        DeclareLaunchArgument('controller_file', default_value=''),
        DeclareLaunchArgument('experiments_file', default_value=''),
        ctrl,
        RegisterEventHandler(OnProcessExit(target_action=ctrl, on_exit=[EmitEvent(event=Shutdown())])),
    ])
