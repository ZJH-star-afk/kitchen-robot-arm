#!/usr/bin/env python3

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import JointTrajectoryControllerState
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from robotic_arm_interfaces.action import ExecuteMotion
from robotic_arm_interfaces.msg import CanBusStatus
from robotic_arm_interfaces.srv import (
    GetGravityCompensation,
    GetMotorGains,
    ListMotionPresets,
    SetGravityCompensation,
    SetMotorGains,
)
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_JOINT_NAMES = [
    'joint1',
    'joint2',
    'joint3',
    'joint4',
    'joint5',
    'joint6',
]

GRIPPER_JOINT_NAME = 'gripper_1_joint'

JOINT_NAMES = [
    *ARM_JOINT_NAMES,
    'gripper_1_joint',
]


class DashboardState:

    def __init__(self):
        self.lock = threading.Lock()
        self.current_positions = {name: 0.0 for name in JOINT_NAMES}
        self.current_velocities = {name: 0.0 for name in JOINT_NAMES}
        self.current_efforts = {name: 0.0 for name in JOINT_NAMES}
        self.last_reference = {name: 0.0 for name in JOINT_NAMES}
        self.controller_desired = {name: 0.0 for name in ARM_JOINT_NAMES}
        self.controller_desired_velocities = {name: 0.0 for name in ARM_JOINT_NAMES}
        self.controller_actual = {name: 0.0 for name in ARM_JOINT_NAMES}
        self.controller_error = {name: 0.0 for name in ARM_JOINT_NAMES}
        self.controller_velocity_error = {name: 0.0 for name in ARM_JOINT_NAMES}
        self.motor_gains = {
            name: {'kp': 0.0, 'kd': 0.0}
            for name in JOINT_NAMES
        }
        self.gain_limits = {
            'min_kp': 0.0,
            'max_kp': 80.0,
            'min_kd': 0.0,
            'max_kd': 5.0,
        }
        self.gravity_compensation = {
            'enabled': False,
            'scale': 0.0,
            'max_effort': 2.0,
            'joints': {
                name: {'enabled': name in ARM_JOINT_NAMES, 'scale': 1.0, 'sign': 1.0}
                for name in JOINT_NAMES
            },
        }
        self.can_bus_status = {
            'window_seconds': 0.0,
            'total_tx_count': 0,
            'total_tx_hz': 0.0,
            'total_rx_count': 0,
            'total_rx_hz': 0.0,
            'total_write_fail_count': 0,
            'total_write_fail_hz': 0.0,
            'consecutive_write_failures': 0,
            'motors': [],
            'commands': [],
        }

    def update_joint_state(self, msg: JointState):
        with self.lock:
            for index, name in enumerate(msg.name):
                if name not in self.current_positions:
                    continue
                if index < len(msg.position):
                    self.current_positions[name] = msg.position[index]
                if index < len(msg.velocity):
                    self.current_velocities[name] = msg.velocity[index]
                if index < len(msg.effort):
                    self.current_efforts[name] = msg.effort[index]

    def snapshot(self):
        with self.lock:
            return {
                'joint_names': JOINT_NAMES,
                'current_positions': dict(self.current_positions),
                'current_velocities': dict(self.current_velocities),
                'current_efforts': dict(self.current_efforts),
                'last_reference': dict(self.last_reference),
                'controller_desired': dict(self.controller_desired),
                'controller_desired_velocities': dict(self.controller_desired_velocities),
                'controller_actual': dict(self.controller_actual),
                'controller_error': dict(self.controller_error),
                'controller_velocity_error': dict(self.controller_velocity_error),
                'motor_gains': dict(self.motor_gains),
                'gain_limits': dict(self.gain_limits),
                'gravity_compensation': json.loads(json.dumps(self.gravity_compensation)),
                'can_bus_status': json.loads(json.dumps(self.can_bus_status)),
            }

    def set_reference(self, positions):
        with self.lock:
            for name, value in positions.items():
                if name in self.last_reference:
                    self.last_reference[name] = value

    def update_controller_state(self, msg: JointTrajectoryControllerState):
        with self.lock:
            for index, name in enumerate(msg.joint_names):
                if name not in self.controller_desired:
                    continue
                reference_positions = msg.reference.positions
                reference_velocities = msg.reference.velocities
                feedback_positions = msg.feedback.positions
                if len(reference_positions) == 0:
                    reference_positions = msg.desired.positions
                if len(reference_velocities) == 0:
                    reference_velocities = msg.desired.velocities
                if len(feedback_positions) == 0:
                    feedback_positions = msg.actual.positions
                if index < len(reference_positions):
                    self.controller_desired[name] = reference_positions[index]
                if index < len(reference_velocities):
                    self.controller_desired_velocities[name] = reference_velocities[index]
                if index < len(feedback_positions):
                    self.controller_actual[name] = feedback_positions[index]
                if index < len(msg.error.positions):
                    self.controller_error[name] = msg.error.positions[index]
                if index < len(msg.error.velocities):
                    self.controller_velocity_error[name] = msg.error.velocities[index]

    def update_can_bus_status(self, msg: CanBusStatus):
        with self.lock:
            self.can_bus_status = {
                'window_seconds': msg.window_seconds,
                'total_tx_count': msg.total_tx_count,
                'total_tx_hz': msg.total_tx_hz,
                'total_rx_count': msg.total_rx_count,
                'total_rx_hz': msg.total_rx_hz,
                'total_write_fail_count': msg.total_write_fail_count,
                'total_write_fail_hz': msg.total_write_fail_hz,
                'consecutive_write_failures': msg.consecutive_write_failures,
                'motors': [
                    {
                        'joint_name': item.joint_name,
                        'can_id': item.can_id,
                        'control_mode': item.control_mode,
                        'tx_count': item.tx_count,
                        'tx_hz': item.tx_hz,
                        'rx_count': item.rx_count,
                        'rx_hz': item.rx_hz,
                        'last_rx_age_ms': item.last_rx_age_ms,
                        'write_fail_count': item.write_fail_count,
                        'write_fail_hz': item.write_fail_hz,
                        'consecutive_write_failures': item.consecutive_write_failures,
                    }
                    for item in msg.motors
                ],
                'commands': [
                    {
                        'command_type': item.command_type,
                        'tx_count': item.tx_count,
                        'tx_hz': item.tx_hz,
                        'fail_count': item.fail_count,
                        'fail_hz': item.fail_hz,
                    }
                    for item in msg.commands
                ],
            }

    def update_motor_gains(self, joint_names, kp_values, kd_values, limits):
        with self.lock:
            for index, name in enumerate(joint_names):
                if name not in self.motor_gains:
                    continue
                if index < len(kp_values):
                    self.motor_gains[name]['kp'] = kp_values[index]
                if index < len(kd_values):
                    self.motor_gains[name]['kd'] = kd_values[index]
            self.gain_limits.update(limits)

    def update_gravity_compensation(self, payload):
        with self.lock:
            self.gravity_compensation['enabled'] = payload['enabled']
            self.gravity_compensation['scale'] = payload['scale']
            self.gravity_compensation['max_effort'] = payload['max_effort']
            for index, name in enumerate(payload['joint_names']):
                if name not in self.gravity_compensation['joints']:
                    continue
                joint_payload = self.gravity_compensation['joints'][name]
                if index < len(payload['joint_enabled']):
                    joint_payload['enabled'] = payload['joint_enabled'][index]
                if index < len(payload['joint_scale']):
                    joint_payload['scale'] = payload['joint_scale'][index]
                if index < len(payload['joint_sign']):
                    joint_payload['sign'] = payload['joint_sign'][index]


class JointDebugDashboard(Node):

    def __init__(self):
        super().__init__('joint_debug_dashboard')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8765)
        self.declare_parameter('trajectory_duration', 2.0)
        self.declare_parameter('max_joint_speed', 0.25)

        self.state = DashboardState()
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.execute_motion_client = ActionClient(
            self, ExecuteMotion, '/arm/execute_motion')
        self.get_gains_client = self.create_client(
            GetMotorGains, '/arm_hardware/get_motor_gains')
        self.set_gains_client = self.create_client(
            SetMotorGains, '/arm_hardware/set_motor_gains')
        self.get_gravity_client = self.create_client(
            GetGravityCompensation, '/arm_hardware/get_gravity_compensation')
        self.set_gravity_client = self.create_client(
            SetGravityCompensation, '/arm_hardware/set_gravity_compensation')
        self.list_presets_client = self.create_client(
            ListMotionPresets, '/arm/list_motion_presets')
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self.handle_joint_state, 20)
        self.controller_state_subscription = self.create_subscription(
            JointTrajectoryControllerState,
            '/arm_controller/controller_state',
            self.handle_controller_state,
            20)
        self.can_bus_status_subscription = self.create_subscription(
            CanBusStatus,
            '/arm_hardware/canfd_bus_status',
            self.handle_can_bus_status,
            10)
        self.last_gripper_goal = None

        self.web_root = Path(get_package_share_directory('robotic_arm_dashboard')) / 'web'
        self.host = self.get_parameter('host').get_parameter_value().string_value
        self.port = self.get_parameter('port').get_parameter_value().integer_value
        self.trajectory_duration = (
            self.get_parameter('trajectory_duration').get_parameter_value().double_value)
        self.max_joint_speed = (
            self.get_parameter('max_joint_speed').get_parameter_value().double_value)

        handler = self._make_handler()
        self.http_server = ThreadingHTTPServer((self.host, self.port), handler)
        self.http_server.dashboard_node = self
        self.server_thread = threading.Thread(
            target=self.http_server.serve_forever, daemon=True)
        self.server_thread.start()
        self.get_logger().info(
            f'Joint debug dashboard ready at http://{self.host}:{self.port}')

    def destroy_node(self):
        self.http_server.shutdown()
        self.http_server.server_close()
        return super().destroy_node()

    def handle_joint_state(self, msg: JointState):
        self.state.update_joint_state(msg)

    def handle_controller_state(self, msg: JointTrajectoryControllerState):
        self.state.update_controller_state(msg)

    def handle_can_bus_status(self, msg: CanBusStatus):
        self.state.update_can_bus_status(msg)

    def publish_reference(self, positions):
        self.state.set_reference(positions)
        self.publish_arm_reference(positions)
        self.publish_gripper_reference(positions)

    def execute_preset_motion(self, preset_name):
        if not preset_name:
            return {'ok': False, 'message': f'unknown preset: {preset_name}'}
        if not self.execute_motion_client.wait_for_server(timeout_sec=0.2):
            return {
                'ok': False,
                'message': 'arm execute_motion action server is not available',
            }

        goal = ExecuteMotion.Goal()
        goal.task_name = preset_name
        self.execute_motion_client.send_goal_async(goal)
        return {'ok': True, 'message': f'preset {preset_name} sent'}

    def list_motion_presets(self):
        if not self.list_presets_client.wait_for_service(timeout_sec=0.2):
            return {
                'ok': False,
                'message': 'arm list_motion_presets service is not available',
                'presets': [],
            }

        request = ListMotionPresets.Request()
        response = self._call_service(self.list_presets_client, request)
        if response is None:
            return {
                'ok': False,
                'message': 'list_motion_presets service timeout',
                'presets': [],
            }

        presets = []
        for index, name in enumerate(response.names):
            speed_scale = 0.0
            if index < len(response.speed_scales):
                speed_scale = response.speed_scales[index]
            presets.append({
                'name': name,
                'label': name.replace('_', ' ').title(),
                'speed_scale': speed_scale,
            })
        return {
            'ok': response.success,
            'message': response.message,
            'presets': presets,
        }

    def refresh_motor_gains(self):
        if not self.get_gains_client.wait_for_service(timeout_sec=0.2):
            return {
                'ok': False,
                'message': 'arm_hardware get_motor_gains service is not available',
            }

        request = GetMotorGains.Request()
        response = self._call_service(self.get_gains_client, request)
        if response is None:
            return {'ok': False, 'message': 'get_motor_gains service timeout'}

        limits = {
            'min_kp': response.min_kp,
            'max_kp': response.max_kp,
            'min_kd': response.min_kd,
            'max_kd': response.max_kd,
        }
        self.state.update_motor_gains(
            response.joint_names, response.kp, response.kd, limits)
        return {
            'ok': response.success,
            'message': response.message,
            'motor_gains': self.state.snapshot()['motor_gains'],
            'gain_limits': limits,
        }

    def set_motor_gain(self, joint_name, kp, kd):
        if joint_name not in JOINT_NAMES:
            return {'ok': False, 'message': f'unknown joint: {joint_name}'}
        if not self.set_gains_client.wait_for_service(timeout_sec=0.2):
            return {
                'ok': False,
                'message': 'arm_hardware set_motor_gains service is not available',
            }

        request = SetMotorGains.Request()
        request.joint_name = joint_name
        request.kp = float(kp)
        request.kd = float(kd)
        response = self._call_service(self.set_gains_client, request)
        if response is None:
            return {'ok': False, 'message': 'set_motor_gains service timeout'}

        if response.success:
            self.state.update_motor_gains(
                [joint_name], [response.applied_kp], [response.applied_kd], {})
        return {
            'ok': response.success,
            'message': response.message,
            'applied_kp': response.applied_kp,
            'applied_kd': response.applied_kd,
        }

    def refresh_gravity_compensation(self):
        if not self.get_gravity_client.wait_for_service(timeout_sec=0.2):
            return {
                'ok': False,
                'message': 'arm_hardware get_gravity_compensation service is not available',
            }

        request = GetGravityCompensation.Request()
        response = self._call_service(self.get_gravity_client, request)
        if response is None:
            return {'ok': False, 'message': 'get_gravity_compensation service timeout'}

        payload = {
            'enabled': response.enabled,
            'scale': response.scale,
            'max_effort': response.max_effort,
            'joint_names': response.joint_names,
            'joint_enabled': response.joint_enabled,
            'joint_scale': response.joint_scale,
            'joint_sign': response.joint_sign,
        }
        if response.success:
            self.state.update_gravity_compensation(payload)

        return {
            'ok': response.success,
            'message': response.message,
            'gravity_compensation': self.state.snapshot()['gravity_compensation'],
        }

    def set_gravity_compensation(
        self,
        enabled,
        scale,
        max_effort,
        joint_name,
        joint_enabled,
        joint_scale,
        joint_sign,
    ):
        if joint_name and joint_name not in JOINT_NAMES:
            return {'ok': False, 'message': f'unknown joint: {joint_name}'}
        if not self.set_gravity_client.wait_for_service(timeout_sec=0.2):
            return {
                'ok': False,
                'message': 'arm_hardware set_gravity_compensation service is not available',
            }

        request = SetGravityCompensation.Request()
        request.enabled = bool(enabled)
        request.scale = float(scale)
        request.max_effort = float(max_effort)
        request.joint_name = joint_name
        request.joint_enabled = bool(joint_enabled)
        request.joint_scale = float(joint_scale)
        request.joint_sign = float(joint_sign)
        response = self._call_service(self.set_gravity_client, request)
        if response is None:
            return {'ok': False, 'message': 'set_gravity_compensation service timeout'}

        if response.success:
            self.refresh_gravity_compensation()
        return {
            'ok': response.success,
            'message': response.message,
            'gravity_compensation': self.state.snapshot()['gravity_compensation'],
        }

    def _call_service(self, client, request, timeout_sec=1.0):
        event = threading.Event()
        result = {'response': None}
        future = client.call_async(request)

        def done_callback(done_future):
            try:
                result['response'] = done_future.result()
            finally:
                event.set()

        future.add_done_callback(done_callback)
        if not event.wait(timeout_sec):
            return None
        return result['response']

    def publish_arm_reference(self, positions):
        if not all(name in positions for name in ARM_JOINT_NAMES):
            return

        if not self.arm_client.wait_for_server(timeout_sec=0.2):
            self.get_logger().warning('arm_controller action server is not available')
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINT_NAMES)

        snapshot = self.state.snapshot()
        current_positions = snapshot['current_positions']
        start_positions = [
            float(current_positions.get(name, positions[name]))
            for name in ARM_JOINT_NAMES
        ]
        target_positions = [float(positions[name]) for name in ARM_JOINT_NAMES]
        max_distance = max(
            abs(target - start)
            for start, target in zip(start_positions, target_positions)
        )
        duration = self.trajectory_duration
        if self.max_joint_speed > 0.0:
            duration = max(duration, max_distance / self.max_joint_speed)

        start_point = JointTrajectoryPoint()
        start_point.positions = start_positions
        start_point.velocities = [0.0] * len(ARM_JOINT_NAMES)
        start_point.time_from_start.sec = 0
        start_point.time_from_start.nanosec = 100000000

        target_point = JointTrajectoryPoint()
        target_point.positions = target_positions
        target_point.velocities = [0.0] * len(ARM_JOINT_NAMES)

        duration_nanoseconds = int(duration * 1e9)
        target_point.time_from_start.sec = duration_nanoseconds // 1000000000
        target_point.time_from_start.nanosec = duration_nanoseconds % 1000000000
        goal.trajectory.points.append(start_point)
        goal.trajectory.points.append(target_point)
        self.arm_client.send_goal_async(goal)

    def publish_gripper_reference(self, positions):
        if GRIPPER_JOINT_NAME not in positions:
            return

        target_position = float(positions[GRIPPER_JOINT_NAME])
        if (
            self.last_gripper_goal is not None and
            abs(self.last_gripper_goal - target_position) < 1e-4
        ):
            return

        if not self.gripper_client.wait_for_server(timeout_sec=0.2):
            self.get_logger().warning('gripper action server is not available')
            return

        goal = GripperCommand.Goal()
        goal.command.position = target_position
        goal.command.max_effort = 0.0
        self.gripper_client.send_goal_async(goal)
        self.last_gripper_goal = target_position

    def _make_handler(self):
        web_root = self.web_root

        class Handler(BaseHTTPRequestHandler):

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    self._serve_file(web_root / 'index.html', 'text/html; charset=utf-8')
                    return
                if self.path == '/joint_debug.html':
                    self._serve_file(web_root / 'joint_debug.html', 'text/html; charset=utf-8')
                    return
                if self.path == '/motor_scope.html':
                    self._serve_file(web_root / 'motor_scope.html', 'text/html; charset=utf-8')
                    return
                if self.path == '/can_bus_monitor.html':
                    self._serve_file(
                        web_root / 'can_bus_monitor.html',
                        'text/html; charset=utf-8')
                    return
                if self.path == '/api/state':
                    self._send_json(self.server.dashboard_node.state.snapshot())
                    return
                if self.path == '/api/can_bus':
                    self._send_json(
                        self.server.dashboard_node.state.snapshot()['can_bus_status'])
                    return
                if self.path == '/api/gains':
                    payload = self.server.dashboard_node.refresh_motor_gains()
                    self._send_json(payload)
                    return
                if self.path == '/api/gravity':
                    payload = self.server.dashboard_node.refresh_gravity_compensation()
                    self._send_json(payload)
                    return
                if self.path == '/api/presets':
                    self._send_json(self.server.dashboard_node.list_motion_presets())
                    return
                self.send_error(HTTPStatus.NOT_FOUND, 'Not found')

            def do_POST(self):
                if self.path == '/api/reference':
                    self._handle_reference()
                    return
                if self.path == '/api/gains':
                    self._handle_gains()
                    return
                if self.path == '/api/gravity':
                    self._handle_gravity()
                    return
                if self.path == '/api/preset':
                    self._handle_preset()
                    return
                self.send_error(HTTPStatus.NOT_FOUND, 'Not found')

            def _handle_reference(self):
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length)
                payload = json.loads(body.decode('utf-8'))
                positions = payload.get('positions', {})
                filtered = {
                    name: float(positions[name])
                    for name in JOINT_NAMES
                    if name in positions
                }
                self.server.dashboard_node.publish_reference(filtered)
                self._send_json({'ok': True})

            def _handle_gains(self):
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length)
                payload = json.loads(body.decode('utf-8'))
                joint_name = payload.get('joint_name', '')
                kp = payload.get('kp')
                kd = payload.get('kd')
                if kp is None or kd is None:
                    self.send_error(HTTPStatus.BAD_REQUEST, 'kp and kd are required')
                    return
                result = self.server.dashboard_node.set_motor_gain(joint_name, kp, kd)
                self._send_json(result)

            def _handle_gravity(self):
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length)
                payload = json.loads(body.decode('utf-8'))
                result = self.server.dashboard_node.set_gravity_compensation(
                    payload.get('enabled', False),
                    payload.get('scale', 0.0),
                    payload.get('max_effort', 2.0),
                    payload.get('joint_name', ''),
                    payload.get('joint_enabled', False),
                    payload.get('joint_scale', 1.0),
                    payload.get('joint_sign', 1.0),
                )
                self._send_json(result)

            def _handle_preset(self):
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length)
                payload = json.loads(body.decode('utf-8'))
                preset_name = payload.get('name', '')
                result = self.server.dashboard_node.execute_preset_motion(preset_name)
                self._send_json(result)

            def log_message(self, fmt, *args):
                return

            def _serve_file(self, path, content_type):
                data = path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def _send_json(self, payload):
                data = json.dumps(payload).encode('utf-8')
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        return Handler


def main():
    rclpy.init()
    node = JointDebugDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
