#!/usr/bin/env python3
"""Exercise both real hardware plugins against ROS service/topic doubles only.

Does not load any physical driver, SDK connection, camera or serial device.
Run in a sourced workspace; a separate ROS domain is selected before ROS starts.
"""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain-id', type=int, default=92)
    args = parser.parse_args()
    if not 0 <= args.domain_id <= 232:
        parser.error('--domain-id must be between 0 and 232')
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.pop('ROS_STATIC_PEERS', None)
    import rclpy
    import xacro
    import yaml
    from ament_index_python.packages import get_package_share_directory as share
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from dexh13_hand.srv import SetControlMode as HandMode
    from diana_msgs.msg import ServoJ, TorqueCommand
    from diana_msgs.srv import SetControlMode as ArmMode
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from std_srvs.srv import SetBool, Trigger
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration

    rclpy.init()
    node = rclpy.create_node('dexman_mock_drivers')
    processes = []
    events, torque_messages, hand_commands = [], [], []
    servo_messages = []
    positions, names, publishers = {}, {}, {}
    feedback_enabled = {'left': True, 'right': True}
    temp = Path(tempfile.mkdtemp(prefix='dexman_bridge_'))
    log = (temp / 'processes.log').open('w')
    print(f'Mock-driver bridge check, ROS domain {args.domain_id}; logs: {temp}', flush=True)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)

    def until(predicate, timeout=30):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < deadline, 'Bridge check timed out'
            spin(0.01)

    def service(kind, topic):
        def callback(request, response):
            events.append((topic, getattr(request, 'mode_name',
                                         getattr(request, 'mode', getattr(request, 'data', None)))))
            response.success = True
            response.message = 'mock only'
            return response
        node.create_service(kind, topic, callback)

    def arm_command(side, message):
        servo_messages.append((side, list(message.positions)))
        positions[side] = list(message.positions)

    def hand_command(side, message):
        hand_commands.append((side, message))
        ordered = dict(zip(message.name, message.position))
        # Passive slots retain their measured values; they have no motor.
        for i, name in enumerate(names[side + '_hand']):
            if not any(f'{finger}_joint4' in name for finger in ('index', 'middle', 'ring')):
                positions[side + '_hand'][i] = ordered[name]

    for side in ('left', 'right'):
        names[side] = [f'{side}_joint{i}' for i in range(1, 8)]
        positions[side] = [0.1, 0.0, 0.0, 0.4, 0.0, 0.0, 0.0]
        names[side + '_hand'] = [f'{side}_{finger}_joint{i}'
                                for finger in ('index', 'middle', 'ring', 'thumb')
                                for i in range(1, 5)]
        positions[side + '_hand'] = [0.02] * 16
        for topic in ('release_brake', 'stop'):
            service(Trigger, f'/diana7_{side}/{topic}')
        service(SetBool, f'/diana7_{side}/ros2_control/enable_torque_receiver')
        service(ArmMode, f'/diana7_{side}/ros2_control/set_control_mode')
        service(HandMode, f'/dexh13_{side}/ros2_control/set_control_mode')
        service(SetBool, f'/dexh13_{side}/enable_motor')
        publishers[side] = node.create_publisher(JointState, f'/diana7_{side}/joint_states', 1)
        publishers[side + '_hand'] = node.create_publisher(
            JointState, f'/dexh13_{side}/joint_states', 1)
        node.create_subscription(ServoJ, f'/diana7_{side}/ros2_control/servo_j',
                                 lambda msg, s=side: arm_command(s, msg), 1)
        node.create_subscription(TorqueCommand, f'/diana7_{side}/ros2_control/torque',
                                 lambda msg, s=side: torque_messages.append((s, msg)), 1)
        node.create_subscription(JointState, f'/dexh13_{side}/ros2_control/joint_position_cmd',
                                 lambda msg, s=side: hand_command(s, msg), 1)

    def publish_states():
        for key, publisher in publishers.items():
            if not feedback_enabled[key.split('_')[0]]:
                continue
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            # Deliberately reverse feedback to check name-based mapping.
            msg.name = names[key][::-1]
            msg.position = positions[key][::-1]
            if not key.endswith('_hand'):
                msg.velocity = [0.0] * 7
                msg.effort = [0.0] * 7
            publisher.publish(msg)
    node.create_timer(0.01, publish_states)

    def start(command):
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    def call(client, request):
        assert client.wait_for_service(timeout_sec=10)
        future = client.call_async(request)
        until(future.done)
        return future.result()

    try:
        xml = xacro.process_file(str(Path(share('diana_hardware'))
                                      / 'urdf/dexman.ros2_control.urdf.xacro'),
                                 mappings={'hardware_backend': 'real'}).toxml()
        model_file = temp / 'model.yaml'
        model_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'robot_description': xml, 'use_sim_time': False}}}))
        start(['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
               '--ros-args', '--params-file', str(model_file)])
        start(['ros2', 'run', 'controller_manager', 'ros2_control_node', '--ros-args',
               '--params-file', str(Path(share('dexman_control')) / 'config/controllers.yaml'),
               '--params-file', str(model_file)])
        active = ['joint_state_broadcaster', 'left_arm_controller', 'right_arm_controller',
                  'left_hand_controller', 'right_hand_controller']
        spawner = start(['ros2', 'run', 'controller_manager', 'spawner', *active,
                         '--controller-manager-timeout', '45'])
        until(lambda: spawner.poll() is not None, 60)
        assert spawner.returncode == 0, f'Spawner failed; see {temp}'
        until(lambda: all(any(event[0] == f'/diana7_{s}/release_brake' for event in events)
                          for s in ('left', 'right')))
        until(lambda: len(servo_messages) > 10 and len(hand_commands) > 5)
        assert all(abs(command[1][3] - 0.4) < 1e-6 for command in servo_messages)
        print('Both arms and hands seeded from measured positions; no homing.', flush=True)

        for side in ('left', 'right'):
            pub = node.create_publisher(JointTrajectory, f'/{side}_arm_controller/joint_trajectory', 1)
            hand_pub = node.create_publisher(JointTrajectory, f'/{side}_hand_controller/joint_trajectory', 1)
            spin(0.3)
            target = list(positions[side])
            target[0] += 0.05
            message = JointTrajectory(joint_names=names[side], points=[JointTrajectoryPoint(
                positions=target, time_from_start=Duration(sec=1))])
            pub.publish(message)
            commanded = [name for name in names[side + '_hand'] if not any(
                f'{finger}_joint4' in name for finger in ('index', 'middle', 'ring'))]
            hand_pub.publish(JointTrajectory(joint_names=commanded, points=[JointTrajectoryPoint(
                positions=[0.08] * 13, time_from_start=Duration(sec=1))]))
            spin(1.5)
            assert abs(positions[side][0] - target[0]) < 0.002
            assert abs(positions[side + '_hand'][2] - 0.08) < 0.002
            assert positions[side + '_hand'][3] == 0.02
            forwarded = next(msg for s, msg in reversed(hand_commands) if s == side)
            assert len(forwarded.position) == 16 and forwarded.position[3] == 0.02
            node.destroy_publisher(pub)
            node.destroy_publisher(hand_pub)
        print('Both joint controllers forward arm and 13-DOF hand commands correctly.', flush=True)

        spawner = start(['ros2', 'run', 'controller_manager', 'spawner',
                         'left_torque_controller', '--inactive'])
        until(lambda: spawner.poll() is not None)
        assert spawner.returncode == 0
        switch_client = node.create_client(SwitchController, '/controller_manager/switch_controller')
        request = SwitchController.Request()
        request.activate_controllers = ['left_torque_controller']
        request.deactivate_controllers = ['left_arm_controller']
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 15
        assert call(switch_client, request).ok
        pub = node.create_publisher(Float64MultiArray, '/left_torque_controller/commands', 1)
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            pub.publish(Float64MultiArray(data=[0.3] + [0.0] * 6))
            spin(0.02)
        assert any(side == 'left' and list(msg.torque) == [0.3] + [0.0] * 6
                   for side, msg in torque_messages)
        assert ('/diana7_left/ros2_control/set_control_mode', 'joint_impedance') in events
        assert ('/diana7_left/ros2_control/enable_torque_receiver', True) in events
        spin(0.4)
        client = node.create_client(ListControllers, '/controller_manager/list_controllers')
        states = {c.name: c.state for c in call(client, ListControllers.Request()).controller}
        assert states['left_torque_controller'] == 'inactive'
        print('Additional torque forwarding, mode services and watchdog passed.', flush=True)

        stops = sum(topic == '/diana7_right/stop' for topic, _ in events)
        feedback_enabled['right'] = False
        until(lambda: sum(topic == '/diana7_right/stop' for topic, _ in events) > stops)
        spin(0.2)
        count = len(servo_messages)
        spin(0.3)
        assert len(servo_messages) == count, 'Commands continued after feedback loss'
        print('Feedback loss stops hardware and suppresses further commands.', flush=True)
        print('All mock-driver hardware bridge checks passed.', flush=True)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        deadline = time.monotonic() + 8
        while any(p.poll() is None for p in processes) and time.monotonic() < deadline:
            spin(0.02)
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


if __name__ == '__main__':
    main()
