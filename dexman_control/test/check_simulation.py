#!/usr/bin/env python3
"""Launch only Gazebo in an isolated domain and verify the public controllers.

Run after sourcing the built workspace. No physical driver is started.
Logs survive in the printed temporary directory, including on test failure.
"""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid


def verify():
    import numpy as np
    import pinocchio as pin
    import rclpy
    import xacro
    from ament_index_python.packages import get_package_share_directory as share
    from builtin_interfaces.msg import Duration
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import PoseStamped
    from rclpy.action import ActionClient
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from trajectory_msgs.msg import JointTrajectoryPoint
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('dexman_simulation_check', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    state = {}
    subscription = node.create_subscription(
        JointState, '/joint_states',
        lambda msg: state.update(zip(msg.name, msg.position)), 10)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)

    def wait(future, timeout=20):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert future.done(), 'ROS request timed out'
        return future.result()

    switch_client = node.create_client(
        SwitchController, '/controller_manager/switch_controller')
    list_client = node.create_client(
        ListControllers, '/controller_manager/list_controllers')

    def controllers():
        response = wait(list_client.call_async(ListControllers.Request()))
        return {controller.name: controller.state for controller in response.controller}

    def switch(activate, deactivate=None):
        request = SwitchController.Request()
        request.activate_controllers = [activate]
        request.deactivate_controllers = [deactivate] if deactivate else []
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 15
        assert wait(switch_client.call_async(request)).ok, 'Controller switch failed'

    def trajectory(controller, names, target):
        client = ActionClient(
            node, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory')
        assert client.wait_for_server(timeout_sec=10), controller
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=target, time_from_start=Duration(sec=2))]
        handle = wait(client.send_goal_async(goal))
        assert handle.accepted, controller
        result = wait(handle.get_result_async()).result
        assert result.error_code == 0, result.error_string
        spin(0.6)
        error = max(abs(state[joint] - value) for joint, value in zip(names, target))
        print(f'{controller}: trajectory error {error:.6g} rad', flush=True)
        assert error < 0.02, (controller, {j: (state[j], t) for j, t in zip(names, target)})
        client.destroy()

    try:
        assert list_client.wait_for_service(timeout_sec=60), 'Controller manager unavailable'
        assert switch_client.wait_for_service(timeout_sec=10)
        expected = {'joint_state_broadcaster': 'active'}
        for side in ('left', 'right'):
            expected.update({f'{side}_arm_controller': 'active',
                             f'{side}_hand_controller': 'active',
                             f'{side}_pose_controller': 'inactive',
                             f'{side}_torque_controller': 'inactive'})
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if controllers() == expected and len(state) == 46:
                break
            spin(0.1)
        assert controllers() == expected, controllers()
        assert len(state) == 46, f'Expected 46 measured joints, received {len(state)}'
        anchor = tf_buffer.lookup_transform('world', 'base_link', rclpy.time.Time())
        assert abs(anchor.transform.translation.z - 0.77) < 1e-9
        print('world -> base_link: Z = 0.77 m', flush=True)
        xml = xacro.process_file(
            str(Path(share('diana_hardware')) / 'urdf/dexman.ros2_control.urdf.xacro'),
            mappings={'hardware_backend': 'gazebo'}).toxml()
        model = pin.buildModelFromXML(xml)
        data = model.createData()
        q = pin.neutral(model)

        def pose(side):
            for name, value in state.items():
                if model.existJointName(name):
                    q[model.joints[model.getJointId(name)].idx_q] = value
            pin.framesForwardKinematics(model, data, q)
            return (data.oMf[model.getFrameId(f'{side}_base_link')].inverse()
                    * data.oMf[model.getFrameId(f'{side}_tool0')])

        for side in ('left', 'right'):
            arm = [f'{side}_joint{i}' for i in range(1, 8)]
            target = [state[joint] for joint in arm]
            target[0] += 0.06 if side == 'left' else -0.06
            trajectory(f'{side}_arm_controller', arm, target)
            hand = [f'{side}_{finger}_joint{i}'
                    for finger in ('index', 'middle', 'ring', 'thumb')
                    for i in range(1, 5) if finger == 'thumb' or i != 4]
            closed = [0.08 if joint.endswith('joint1') else 0.3 for joint in hand]
            for target in (closed, [0.0] * 13, closed):
                trajectory(f'{side}_hand_controller', hand, target)
                for finger in ('index', 'middle', 'ring'):
                    error = abs(state[f'{side}_{finger}_joint3']
                                - state[f'{side}_{finger}_joint4'])
                    assert error < 0.025, (side, finger, error)
            print(f'{side}: all 13 actuators and three passive joints passed '
                  'close/open/close', flush=True)

            switch(f'{side}_pose_controller', f'{side}_arm_controller')
            spin(0.2)
            goal = pose(side).copy()
            goal.translation[0] += 0.01
            goal.rotation = goal.rotation @ pin.exp3(np.array([0.0, 0.02, 0.0]))
            publisher = node.create_publisher(
                PoseStamped, f'/{side}_pose_controller/target_pose', 1)
            message = PoseStamped()
            message.header.frame_id = f'{side}_base_link'
            message.pose.position.x, message.pose.position.y, message.pose.position.z = goal.translation
            quaternion = pin.Quaternion(goal.rotation).coeffs()
            (message.pose.orientation.x, message.pose.orientation.y,
             message.pose.orientation.z, message.pose.orientation.w) = quaternion
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline:
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)
                spin(0.04)
            actual = pose(side)
            translation_error = np.linalg.norm(actual.translation - goal.translation)
            rotation_error = np.linalg.norm(pin.log3(actual.rotation.T @ goal.rotation))
            print(f'{side}: Pose error {translation_error:.6g} m, '
                  f'{rotation_error:.6g} rad', flush=True)
            assert translation_error < 0.003 and rotation_error < 0.01
            node.destroy_publisher(publisher)

            switch(f'{side}_torque_controller', f'{side}_pose_controller')
            publisher = node.create_publisher(
                Float64MultiArray, f'/{side}_torque_controller/commands', 1)

            def torque_for(values, seconds):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    publisher.publish(Float64MultiArray(data=values))
                    spin(0.02)

            initial = np.array([state[joint] for joint in arm])
            torque_for([0.0] * 7, 0.7)
            drift = np.max(np.abs(np.array([state[joint] for joint in arm]) - initial))
            print(f'{side}: zero additional torque drift {drift:.6g} rad', flush=True)
            assert drift < 0.05, (side, initial.tolist(), [state[j] for j in arm])
            initial = np.array([state[joint] for joint in arm])
            torque_for([0.3] + [0.0] * 6, 0.15)
            motion = np.max(np.abs(np.array([state[joint] for joint in arm]) - initial))
            assert motion > 0.0001, f'{side}: nonzero torque had no physical effect'
            # Invalid input must not refresh the command watchdog.
            torque_for([100.0] * 7, 0.7)
            deadline = time.monotonic() + 3
            while controllers()[f'{side}_torque_controller'] != 'inactive':
                assert time.monotonic() < deadline, 'Torque watchdog failed'
                spin(0.05)
            switch(f'{side}_arm_controller')
            spin(0.2)
            assert controllers()[f'{side}_arm_controller'] == 'active'
            node.destroy_publisher(publisher)
            print(f'{side}: nonzero torque, invalid-input watchdog and recovery passed', flush=True)
        # Exercise service/physics thread handoff repeatedly; ECM mutation must
        # stay on the physics thread while the manager switches command modes.
        for _ in range(5):
            for side in ('left', 'right'):
                switch(f'{side}_torque_controller', f'{side}_arm_controller')
                switch(f'{side}_arm_controller', f'{side}_torque_controller')
        print('20 repeated position/torque switches passed.', flush=True)
        print('All simulation checks passed.', flush=True)
    finally:
        tf_listener.unregister()
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain-id', type=int, default=91)
    parser.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker:
        verify()
        return
    if not 0 <= args.domain_id <= 232:
        parser.error('--domain-id must be between 0 and 232')
    log_dir = Path(tempfile.mkdtemp(prefix='dexman_simulation_'))
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain_id),
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               GZ_PARTITION=f'dexman_check_{uuid.uuid4().hex}')
    env.pop('ROS_LOCALHOST_ONLY', None)
    env.pop('ROS_STATIC_PEERS', None)
    print(f'Gazebo-only test, ROS domain {args.domain_id}; logs: {log_dir}', flush=True)
    with (log_dir / 'launch.log').open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', 'dexman_control', 'start_ros2_sim.launch.py', 'gui:=false'],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            result = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), '--worker'],
                env=env, timeout=180)
            if result.returncode:
                raise RuntimeError(f'Simulation verification failed; see {log_dir}/launch.log')
            if process.poll() is not None:
                raise RuntimeError(f'Simulation exited early; see {log_dir}/launch.log')
        finally:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)


if __name__ == '__main__':
    main()
