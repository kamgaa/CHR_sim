"""ROS 2 node that owns and advances the single MuJoCo plant instance."""

from __future__ import annotations

from dataclasses import fields
import os
import threading

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64

from chr_msgs.msg import ChrState, RtkFix

from .actuator_interface import ActuatorInterface
from .mujoco_plant import DEFAULT_TAU_DOWN_S, DEFAULT_TAU_UP_S, MuJoCoPlant
from .navigation import Navigation
from .palletrone_380 import DEFAULT_GRID_M, Palletrone380
from .sensors import SensorConfig
from .state_interface import (make_chr_state, make_imu, make_joint_state, make_mount_state,
                              make_rtk, with_navigation)


class SimulatorNode(Node):
    def __init__(self) -> None:
        super().__init__('chr_mujoco')
        physics_hz = self.declare_parameter('physics_hz', 500.0).value
        publish_hz = self.declare_parameter('publish_hz', 250.0).value
        realtime_factor = self.declare_parameter('realtime_factor', 1.0).value
        render = self.declare_parameter('render', True).value
        timeout_s = self.declare_parameter('command_timeout_s', 0.2).value
        initial_base = self.declare_parameter('initial_base_position', [0.0, 0.0, 1.2]).value
        initial_joints = self.declare_parameter('initial_joint_position', [0.0, 0.0, 0.0]).value
        source = self.declare_parameter('state_source', 'ekf').value
        if source not in ('ekf', 'ground_truth'):
            raise ValueError('state_source must be ekf or ground_truth')
        if physics_hz <= 0.0 or publish_hz <= 0.0 or realtime_factor <= 0.0:
            raise ValueError('physics_hz, publish_hz and realtime_factor must be positive')
        if publish_hz > physics_hz:
            raise ValueError('publish_hz cannot exceed physics_hz')

        tau_up = self.declare_parameter('motor.tau_up_s', DEFAULT_TAU_UP_S).value
        tau_down = self.declare_parameter('motor.tau_down_s', DEFAULT_TAU_DOWN_S).value
        if not self.declare_parameter('motor_lag', True).value:
            tau_up = tau_down = 0.0
        model_380 = self.declare_parameter('palletrone_380_directory', '').value
        self._with_arm = not bool(model_380)
        self._boom = None
        if model_380:
            grid_m = self.declare_parameter('grid_m', DEFAULT_GRID_M).value
            mesh = None
            if self.declare_parameter('boom', False).value:
                mesh = os.path.join(get_package_share_directory('chr_description'),
                                    'meshes', 'arm', 'link4.STL')
            self._plant = Palletrone380(
                model_380, 1. / physics_hz, tau_up_s=tau_up, tau_down_s=tau_down,
                grid_m=grid_m, gripper_mesh=mesh)
            self._boom = self._plant.boom
            if self._boom is not None:
                self._boom_pub = self.create_publisher(JointState, '/chr/xm430/state', 1)
                self._boom_sub = self.create_subscription(
                    Float64, '/chr/xm430/target_deg', self._on_boom_target, 1)
                self.get_logger().info('XM430 independent pitch, link4 and counterweight')
            self.get_logger().info(f'Floor grid {grid_m:g} m' if grid_m else 'Original floor')
            initial_base = self._plant.snapshot().base_position
            self.get_logger().info(f'Palletrone 380 XL430, no arm, loaded from {model_380}')
        else:
            model_path = os.path.join(
                get_package_share_directory('chr_description'), 'mujoco', 'scene.xml')
            flexible = self.declare_parameter('flexible_mount', True).value
            stiffness = self.declare_parameter('mount.stiffness_scale', 1.0).value
            damping = self.declare_parameter('mount.damping_scale', 1.0).value
            self._plant = MuJoCoPlant(
                model_path, 1.0 / physics_hz, initial_base, initial_joints,
                tau_up_s=tau_up, tau_down_s=tau_down, flexible_mount=flexible,
                mount_stiffness_scale=stiffness, mount_damping_scale=damping)
            self.get_logger().info(
                f'Arm mount: flexible, stiffness x{stiffness:g}, damping x{damping:g}'
                if flexible else 'Arm mount: rigid')
        self.get_logger().info(
            f'Rotor speed lag: up={tau_up * 1000:g} ms, down={tau_down * 1000:g} ms')
        self._actuators = ActuatorInterface(
            self, self._plant, timeout_s, with_arm=self._with_arm)
        self._state_pub = self.create_publisher(ChrState, '/chr/state', 1)
        self._truth_pub = self.create_publisher(ChrState, '/chr/ground_truth', 1)
        self._nav = None
        if source == 'ekf':
            cfg = SensorConfig(**{
                f.name: self.declare_parameter(
                    'sensors.' + f.name,
                    list(f.default) if isinstance(f.default, tuple) else f.default).value
                for f in fields(SensorConfig)})
            self._nav = Navigation(cfg, 1. / physics_hz, initial_base, self._plant.model.opt.gravity)
            self._raw_pub = self.create_publisher(Imu, '/chr/imu/raw', 10)
            self._combined_pub = self.create_publisher(Imu, '/chr/imu/combined', 10)
            self._filtered_pub = self.create_publisher(Imu, '/chr/imu/filtered', 10)
            self._rtk_pub = self.create_publisher(RtkFix, '/chr/rtk/fix', 10)
            self.get_logger().info(
                f'IMU heading, LPF + ESKF, RTK {cfg.rtk_hz} Hz, '
                f'delay {cfg.rtk_delay_s} s, seed {cfg.seed}')
        if self._with_arm:
            self._joint_pub = self.create_publisher(JointState, '/joint_states', 1)
            self._mount_pub = self.create_publisher(JointState, '/chr/arm_mount', 1)
            self._marker_sub = self.create_subscription(
                PoseStamped, '/chr/target/tcp_pose', self._on_target_pose, 1)
        self._publish_divisor = max(1, round(physics_hz / publish_hz))
        self._tick = 0
        self._viewer = None
        self._viewer_threads = []
        self._viewer_divisor = max(1, round(physics_hz * realtime_factor / 60.))

        if render:
            try:
                import mujoco.viewer
                before = set(threading.enumerate())
                self._viewer = mujoco.viewer.launch_passive(self._plant.model, self._plant.data)
                if not self._with_arm:
                    with self._viewer.lock():
                        self._viewer.cam.azimuth = 80. if self._boom else 75.
                        self._viewer.cam.elevation = -18. if self._boom else -31.
                        self._viewer.cam.distance = 3.7 if self._boom else 1.95
                        self._viewer.cam.lookat[:] = [0., 0., .46]
                self._viewer_threads = [
                    t for t in threading.enumerate() if t.daemon and t not in before]
            except Exception as error:  # Rendering is optional in headless operation.
                self.get_logger().warning(f'viewer disabled: {error}')

        wall_hz = physics_hz * float(realtime_factor)
        self._timer = self.create_timer(1.0 / wall_hz, self._step)
        self.get_logger().info(
            f'MuJoCo model loaded: nq={self._plant.model.nq}, nv={self._plant.model.nv}, '
            f'nu={self._plant.model.nu}, physics_hz={physics_hz:.1f}, state_source={source}')

    def _on_boom_target(self, msg):
        try:
            accepted = self._boom.set_degrees(msg.data)
            if abs(accepted - msg.data) > 1.e-6:
                self.get_logger().warning(f'XM430 clamped to {accepted:g} deg')
        except ValueError as error:
            self.get_logger().warning(str(error))

    def _on_target_pose(self, message: PoseStamped) -> None:
        p = message.pose.position
        q = message.pose.orientation
        try:
            self._plant.set_target_marker((p.x, p.y, p.z), (q.w, q.x, q.y, q.z))
        except ValueError as error:
            self.get_logger().warning(f'rejected target marker pose: {error}')

    def _step(self) -> None:
        self._actuators.enforce_watchdogs()
        acquisition = self.get_clock().now().to_msg()
        self._plant.step()
        stamp = self.get_clock().now().to_msg()
        if self._nav is not None:
            sample, fix, fused = self._nav.step(
                *self._plant.navigation_sensors(), acquisition, thrust_ratio=self._plant.thrust_ratio())
            self._raw_pub.publish(make_imu(sample.raw, self._nav.imu.raw_variance, stamp))
            if sample.combined is not None:
                self._combined_pub.publish(make_imu(sample.combined, None, stamp))
            self._filtered_pub.publish(make_imu(
                sample.filtered, self._nav.imu.filtered_variance, stamp, sample.attitude))
            if fix is not None:
                self._rtk_pub.publish(make_rtk(fix, fused))
        if self._viewer is not None and self._tick % self._viewer_divisor == 0:
            if self._viewer.is_running():
                if not self._with_arm:
                    with self._viewer.lock():
                        self._plant.update_prop_visuals()
                        # Track translation gently while keeping mouse zoom and rotation.
                        self._viewer.cam.lookat[:] += .08 * (
                            self._plant.data.qpos[:3] - [0., 0., .08] - self._viewer.cam.lookat)
                self._viewer.sync()
            else:
                self._viewer = None
        self._tick += 1
        if self._tick % self._publish_divisor:
            return
        if self._boom is not None:
            angle, speed, torque = self._boom.read()
            msg = JointState()
            msg.header.stamp = stamp
            msg.header.frame_id = 'airframe'
            msg.name = ['xm430_pitch']
            msg.position, msg.velocity, msg.effort = [angle], [speed], [torque]
            self._boom_pub.publish(msg)
        snapshot = self._plant.snapshot()
        self._truth_pub.publish(make_chr_state(snapshot, stamp))
        if self._nav is not None:
            snapshot = with_navigation(snapshot, self._nav.current, sample)
        self._state_pub.publish(make_chr_state(snapshot, stamp))
        if self._with_arm:
            self._joint_pub.publish(make_joint_state(snapshot, stamp))
            self._mount_pub.publish(make_mount_state(*self._plant.mount_state(), stamp))

    def destroy_node(self) -> None:
        if self._viewer is not None:
            self._viewer.close()
        # close() only requests exit. Let launch_passive finish rendering before
        # Python's GLFW shutdown hooks tear down the window on WSLg.
        for thread in self._viewer_threads:
            thread.join(timeout=2.)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            # ros2 launch may deliver a second SIGINT while cleanup is in progress.
            pass
