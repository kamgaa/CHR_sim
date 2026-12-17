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

from chr_msgs.msg import ChrState, RtkFix

from .actuator_interface import ActuatorInterface
from .mujoco_plant import MuJoCoPlant
from .navigation import Navigation
from .sensors import SensorConfig
from .state_interface import (make_chr_state, make_imu, make_joint_state, make_rtk,
                              with_navigation)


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

        model_path = os.path.join(
            get_package_share_directory('chr_description'), 'mujoco', 'scene.xml')
        self._plant = MuJoCoPlant(model_path, 1.0 / physics_hz, initial_base, initial_joints)
        self._actuators = ActuatorInterface(self, self._plant, timeout_s)
        self._state_pub = self.create_publisher(ChrState, '/chr/state', 1)
        self._truth_pub = self.create_publisher(ChrState, '/chr/ground_truth', 1)
        self._nav = None
        if source == 'ekf':
            cfg = SensorConfig(**{
                f.name: self.declare_parameter('sensors.' + f.name, f.default).value
                for f in fields(SensorConfig)})
            self._nav = Navigation(cfg, 1. / physics_hz, initial_base, self._plant.model.opt.gravity)
            self._raw_pub = self.create_publisher(Imu, '/chr/imu/raw', 10)
            self._filtered_pub = self.create_publisher(Imu, '/chr/imu/filtered', 10)
            self._rtk_pub = self.create_publisher(RtkFix, '/chr/rtk/fix', 10)
            self.get_logger().info(
                f'IMU heading, LPF + ESKF, RTK {cfg.rtk_hz} Hz, '
                f'delay {cfg.rtk_delay_s} s, seed {cfg.seed}')
        self._joint_pub = self.create_publisher(JointState, '/joint_states', 1)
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
                self._viewer_threads = [
                    t for t in threading.enumerate() if t.daemon and t not in before]
            except Exception as error:  # Rendering is optional in headless operation.
                self.get_logger().warning(f'viewer disabled: {error}')

        wall_hz = physics_hz * float(realtime_factor)
        self._timer = self.create_timer(1.0 / wall_hz, self._step)
        self.get_logger().info(
            f'CHR model loaded: nq={self._plant.model.nq}, nv={self._plant.model.nv}, '
            f'nu={self._plant.model.nu}, physics_hz={physics_hz:.1f}, state_source={source}')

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
            sample, fix, fused = self._nav.step(*self._plant.navigation_sensors(), acquisition)
            self._raw_pub.publish(make_imu(sample.raw, self._nav.imu.raw_variance, stamp))
            self._filtered_pub.publish(make_imu(
                sample.filtered, self._nav.imu.filtered_variance, stamp, sample.attitude))
            if fix is not None:
                self._rtk_pub.publish(make_rtk(fix, fused))
        if self._viewer is not None and self._tick % self._viewer_divisor == 0:
            if self._viewer.is_running():
                self._viewer.sync()
            else:
                self._viewer = None
        self._tick += 1
        if self._tick % self._publish_divisor:
            return
        snapshot = self._plant.snapshot()
        self._truth_pub.publish(make_chr_state(snapshot, stamp))
        if self._nav is not None:
            snapshot = with_navigation(snapshot, self._nav.current, sample)
        self._state_pub.publish(make_chr_state(snapshot, stamp))
        self._joint_pub.publish(make_joint_state(snapshot, stamp))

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
