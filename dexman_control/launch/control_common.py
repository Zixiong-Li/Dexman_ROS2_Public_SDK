"""Independent ROS 2 control entrypoints shared by real and Gazebo launch."""
import os
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent,
    IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate(backend):
    def setup(context):
        def arg(key):
            return LaunchConfiguration(key).perform(context)

        def enabled(key):
            return arg(key).lower() == 'true'

        hands = {side: arg(side + '_hand') for side in ('left', 'right')}
        if any(value not in ('dh13', 'none') for value in hands.values()):
            raise RuntimeError('ROS 2 control supports left_hand/right_hand := dh13 or none')
        sim = backend == 'gazebo'
        description = xacro.process_file(
            os.path.join(share('diana_hardware'), 'urdf', 'dexman.ros2_control.urdf.xacro'),
            mappings={
                'hardware_backend': backend,
                'simulation': 'true' if sim else 'false',
                'simulation_z_offset': arg('simulation_z_offset') if sim else '0',
                'left_hand': hands['left'], 'right_hand': hands['right'],
                'passive_multiplier': arg('passive_multiplier'),
                'controllers_file': arg('controllers_file'),
                'initial_positions_file': arg('initial_positions_file') if sim else '',
            }).toxml()
        actions = [Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': description, 'use_sim_time': sim}])]
        if sim:
            for package in ('diana_description', 'dexman_description'):
                actions.append(AppendEnvironmentVariable(
                    'GZ_SIM_RESOURCE_PATH', os.path.dirname(share(package))))
            gz_args = [
                '-s' if not enabled('gui') else '',
                '-r' if not enabled('paused') else '', '-v 2', arg('world'),
            ]
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    share('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
                launch_arguments={
                    'gz_args': ' '.join(gz_args), 'on_exit_shutdown': 'true',
                }.items()))
            # DART has no native mimic constraint. Keep mimic in ROS's model;
            # the hardware plugin implements coupling in the physical model.
            physics_model = ET.fromstring(description)
            for joint in physics_model.findall('joint'):
                mimic = joint.find('mimic')
                if mimic is not None:
                    joint.remove(mimic)
            actions.append(Node(
                package='ros_gz_sim', executable='create',
                arguments=['-name', 'dexman', '-param', 'robot_description'],
                parameters=[{'robot_description': ET.tostring(
                    physics_model, encoding='unicode')}], output='screen'))
            actions.append(Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                parameters=[{'use_sim_time': True}], output='screen'))
        else:
            for side in ('left', 'right'):
                # DianaSdk::releaseBrake includes the required settling delay.
                actions.append(Node(
                    package='diana_bringup', executable='diana_node',
                    name='diana7_' + side, output='screen', parameters=[{
                        'robot_id': side, 'robot_ip': arg(side + '_robot_ip'),
                        'joint_names': [side + '_joint' + str(i) for i in range(1, 8)],
                        'ros2_control_mode': True, 'push_period_ms': 10,
                        'admittance.enable': False, 'cartesian_impedance.enable': False,
                    }]))
                if hands[side] == 'dh13':
                    actions.append(Node(
                        package='dexh13_hand', executable='hand_node',
                        name='dexh13_' + side, output='screen', parameters=[{
                            'side': side, 'prefix': side + '_',
                            'frame_id': side + '_palm_link',
                            'hand_port': arg('paxini_' + side + '_hand_port'),
                            'ros2_control_mode': True, 'connect_on_start': True,
                            'enable_on_start': False, 'init_on_start': False,
                            'state_hz': 30.0,
                        }]))
            actions.append(Node(
                package='controller_manager', executable='ros2_control_node',
                output='screen', parameters=[arg('controllers_file')],
                remappings=[('~/robot_description', '/robot_description')]))
            actions.extend(sensor_actions(arg, enabled))
        active = ['joint_state_broadcaster', 'left_arm_controller', 'right_arm_controller']
        active.extend(side + '_hand_controller' for side in ('left', 'right')
                      if hands[side] == 'dh13')
        active_spawner = Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=active + [
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60', '--switch-timeout', '30',
                '--activate-as-group',
            ])
        inactive = [side + '_' + kind + '_controller'
                    for side in ('left', 'right') for kind in ('pose', 'torque')]
        inactive_spawner = Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=inactive + [
                '--inactive', '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60',
            ])

        def failed(event, _context):
            if event.returncode:
                return [EmitEvent(event=Shutdown(
                    reason='Controller loading failed; inspect driver and manager logs'))]
            return []

        def spawned(event, launch_context):
            return failed(event, launch_context) if event.returncode else [inactive_spawner]

        actions.extend([
            RegisterEventHandler(OnProcessExit(
                target_action=inactive_spawner, on_exit=failed)),
            RegisterEventHandler(OnProcessExit(
                target_action=active_spawner, on_exit=spawned)),
            active_spawner,
        ])
        return actions

    defaults = {
        'left_hand': 'dh13', 'right_hand': 'dh13',
        'controllers_file': os.path.join(share('dexman_control'), 'config', 'controllers.yaml'),
        'initial_positions_file': os.path.join(
            share('dexman_control'), 'config', 'initial_positions.yaml'),
        'passive_multiplier': '1.0',
    }
    if backend == 'gazebo':
        defaults.update({
            'gui': 'true', 'paused': 'false', 'simulation_z_offset': '0.77',
            'world': os.path.join(share('dexman_gazebo'), 'worlds', 'dexman.sdf'),
        })
    else:
        defaults.update({
            'left_robot_ip': '192.168.20.2', 'right_robot_ip': '192.168.20.3',
            'paxini_left_hand_port': '/dev/paxini/LEFT',
            'paxini_right_hand_port': '/dev/paxini/RIGHT',
            'left_ft_port': '/dev/left_sri', 'right_ft_port': '/dev/right_sri',
            'enable_ft_sensors': 'true', 'enable_top_camera': 'true',
            'publish_top_camera_cal': 'false', 'top_camera_calibration_name': 'top_camera_cal',
        })
    return LaunchDescription([
        DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()
    ] + [OpaqueFunction(function=setup)])


def sensor_actions(arg, enabled):
    actions = []
    if enabled('enable_ft_sensors'):
        for side in ('left', 'right'):
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    share('sri_ftsensor'), 'launch', 'ftsensor.launch.py')),
                launch_arguments={
                    'name': 'sri_ftsensor_' + side, 'port': arg(side + '_ft_port'),
                    'frame_id': side + '_sensor_link',
                }.items()))
    if enabled('enable_top_camera'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                share('realsense2_camera'), 'launch', 'rs_launch.py')),
            launch_arguments={
                'camera_name': 'camera_top', 'camera_namespace': 'camera',
                'enable_depth': 'true', 'enable_color': 'true',
                'enable_infra': 'false', 'enable_infra1': 'false',
                'pointcloud.enable': 'false', 'pointcloud.ordered_pc': 'true',
                'pointcloud.allow_no_texture_points': 'false',
                'decimation_filter.enable': 'true', 'spatial_filter.enable': 'true',
                'temporal_filter.enable': 'true', 'hole_filling_filter.enable': 'true',
                'align_depth.enable': 'true', 'colorizer.enable': 'false',
                'rgb_camera.color_profile': '1280x720x15',
                'depth_module.depth_profile': '1280x720x15',
                'depth_module.color_profile': '1280x720x15',
                'depth_module.infra_profile': '1280x720x15',
                'publish_tf': 'true', 'tf_publish_rate': '0.0',
                'output': 'screen', 'log_level': 'info',
            }.items()))
    if enabled('publish_top_camera_cal'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                share('easy_handeye2'), 'launch', 'publish.launch.py')),
            launch_arguments={'name': arg('top_camera_calibration_name')}.items()))
    return actions
