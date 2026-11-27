"""Build MoveIt against the same model and clock as the independent control stack."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch, generate_moveit_rviz_launch,
)


def generate(component='both', bringup=False):
    def setup(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)

        sim = arg('use_sim_time').lower() == 'true'
        hardware = Path(get_package_share_directory('diana_hardware'))
        control = Path(get_package_share_directory('dexman_control'))
        config = (MoveItConfigsBuilder('dexman', package_name='dexman_moveit_ros2ctrl')
                  .robot_description(
                      file_path=str(hardware / 'urdf/dexman.ros2_control.urdf.xacro'),
                      mappings={
                          'hardware_backend': 'gazebo' if sim else 'real',
                          'simulation_z_offset': arg('simulation_z_offset'),
                          'controllers_file': str(control / 'config/controllers.yaml'),
                          'initial_positions_file': str(control / 'config/initial_positions.yaml')
                          if sim else '',
                      })
                  .to_moveit_configs())
        actions = [SetParameter(name='use_sim_time', value=sim)]
        if bringup:
            launch_name = 'start_ros2_sim.launch.py' if sim else 'start_ros2_ctrl.launch.py'
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(control / 'launch' / launch_name)),
                launch_arguments={
                    'simulation_z_offset': arg('simulation_z_offset'),
                    'gui': arg('gui'),
                }.items() if sim else {}.items()))
        if component in ('both', 'move_group'):
            actions.append(generate_move_group_launch(config))
        if component == 'rviz' or (component == 'both' and arg('use_rviz').lower() == 'true'):
            actions.append(generate_moveit_rviz_launch(config))
        return actions

    arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='true' if bringup else 'false'),
        DeclareLaunchArgument('simulation_z_offset', default_value='0.77'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
    ]
    if bringup:
        arguments.append(DeclareLaunchArgument('gui', default_value='true'))
    return LaunchDescription(arguments + [OpaqueFunction(function=setup)])
