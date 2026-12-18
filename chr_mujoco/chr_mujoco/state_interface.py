"""Pure conversions from a MuJoCo snapshot to public ROS messages."""

from dataclasses import replace

from chr_msgs.msg import ChrState, RtkFix
from sensor_msgs.msg import Imu, JointState

from .model_names import ARM_JOINTS, MOUNT_JOINTS
from .mujoco_plant import FlightSnapshot, PlantSnapshot
from .navigation import NavState
from .sensors import ImuSample, RtkMeasurement


def with_navigation(snapshot: FlightSnapshot, state: NavState, imu: ImuSample) -> FlightSnapshot:
    """Replace every base feedback channel. Keep the separate arm and TCP data."""
    return replace(snapshot, base_position=state.position, base_quaternion=state.quaternion,
                   base_linear_velocity=state.velocity,
                   base_angular_velocity=imu.filtered[3:] - state.gyro_bias)


def make_imu(values, variance, stamp, attitude=None) -> Imu:
    message = Imu()
    message.header.frame_id = 'base'
    message.header.stamp = stamp
    if attitude is None:
        message.orientation_covariance[0] = -1.
    else:
        # Zero covariance means unknown. This is an inertial attitude with drift.
        q = message.orientation
        q.w, q.x, q.y, q.z = attitude
    a, w = message.linear_acceleration, message.angular_velocity
    a.x, a.y, a.z = values[:3]
    w.x, w.y, w.z = values[3:]
    if variance is not None:
        message.linear_acceleration_covariance[::4] = variance[:3]
        message.angular_velocity_covariance[::4] = variance[3:]
    return message


def make_rtk(fix: RtkMeasurement, fused: bool) -> RtkFix:
    message = RtkFix()
    message.header.frame_id = 'world'
    message.header.stamp = fix.stamp
    message.status = int(fix.status)
    message.position.x, message.position.y, message.position.z = fix.position
    message.variance_m2 = fix.variance.tolist()
    message.fused = fused
    return message


def make_chr_state(snapshot: FlightSnapshot, stamp) -> ChrState:
    message = ChrState()
    message.header.stamp = stamp
    message.header.frame_id = 'world'
    message.base_pose.position.x, message.base_pose.position.y, message.base_pose.position.z = (
        snapshot.base_position)
    (message.base_pose.orientation.w, message.base_pose.orientation.x,
     message.base_pose.orientation.y, message.base_pose.orientation.z) = snapshot.base_quaternion
    (message.base_twist.linear.x, message.base_twist.linear.y,
     message.base_twist.linear.z) = snapshot.base_linear_velocity
    (message.base_twist.angular.x, message.base_twist.angular.y,
     message.base_twist.angular.z) = snapshot.base_angular_velocity
    message.rotor_tilt = snapshot.rotor_tilt.tolist()
    message.rotor_thrust = snapshot.rotor_thrust.tolist()
    if not isinstance(snapshot, PlantSnapshot):
        return message  # No arm or TCP in flight-only mode.
    message.joint_position = snapshot.joint_position.tolist()
    message.joint_velocity = snapshot.joint_velocity.tolist()
    message.joint_torque_meas = snapshot.joint_torque_meas.tolist()
    message.joint_torque_dyn = snapshot.joint_torque_dyn.tolist()
    message.joint_torque_grav = snapshot.joint_torque_grav.tolist()
    message.joint_torque_command = snapshot.joint_torque_command.tolist()
    (message.tcp_pose.position.x, message.tcp_pose.position.y,
     message.tcp_pose.position.z) = snapshot.tcp_position
    (message.tcp_pose.orientation.w, message.tcp_pose.orientation.x,
     message.tcp_pose.orientation.y, message.tcp_pose.orientation.z) = snapshot.tcp_quaternion
    return message


def make_mount_state(position, velocity, stamp) -> JointState:
    """Publish relative mount motion for diagnostics only."""
    message = JointState()
    message.header.stamp = stamp
    message.header.frame_id = 'base'
    message.name = list(MOUNT_JOINTS)
    message.position = position.tolist()
    message.velocity = velocity.tolist()
    return message


def make_joint_state(snapshot: PlantSnapshot, stamp) -> JointState:
    message = JointState()
    message.header.stamp = stamp
    message.name = list(ARM_JOINTS)
    message.position = snapshot.joint_position.tolist()
    message.velocity = snapshot.joint_velocity.tolist()
    message.effort = snapshot.joint_torque_meas.tolist()
    return message
