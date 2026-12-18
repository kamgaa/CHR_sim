"""ROS-independent MuJoCo plant state and actuator access."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import mujoco
import numpy as np

from .model_names import (
    ACTUATORS,
    ARM_JOINTS,
    BASE_JOINT,
    MOUNT_JOINTS,
    ROTOR_TILT_JOINTS,
    SENSORS,
    TARGET_MARKER_BODY,
)


# Generic rotor-speed dynamics from the PX4 Gazebo X500, in seconds.
DEFAULT_TAU_UP_S = 0.0125
DEFAULT_TAU_DOWN_S = 0.025


def _motor_gain(dt: float, tau: float) -> float:
    """Exact first-order update for a held command. Zero bypasses this direction."""
    if not np.isfinite(tau) or tau < 0.0:
        raise ValueError('motor time constants must be finite and non-negative')
    return 1.0 if tau == 0.0 else -np.expm1(-dt / tau)


@dataclass(frozen=True)
class FlightSnapshot:
    base_position: np.ndarray
    base_quaternion: np.ndarray
    base_linear_velocity: np.ndarray
    base_angular_velocity: np.ndarray
    rotor_tilt: np.ndarray
    rotor_thrust: np.ndarray


@dataclass(frozen=True)
class PlantSnapshot(FlightSnapshot):
    joint_position: np.ndarray
    joint_velocity: np.ndarray
    joint_torque_meas: np.ndarray
    joint_torque_dyn: np.ndarray
    joint_torque_grav: np.ndarray
    joint_torque_command: np.ndarray
    tcp_position: np.ndarray
    tcp_quaternion: np.ndarray


class FlightPlant:
    """Rotor drive, command validation and physics shared by both airframes."""

    def _setup_flight(self, body, rotors, servos, timestep, tau_up_s, tau_down_s):
        self._rotor_servos = servos
        if not np.isfinite(timestep) or timestep <= 0.0:
            raise ValueError('MuJoCo timestep must be finite and positive')
        self._gain_up = _motor_gain(timestep, tau_up_s)
        self._gain_down = _motor_gain(timestep, tau_down_s)
        self.model.opt.timestep = float(timestep)
        self._hover_force = float(self.model.body_subtreemass[self.model.body(body).id]
                                  * np.linalg.norm(self.model.opt.gravity))

        self._rotor_actuator_ids = np.asarray([
            self._actuator_ids[name] for name in rotors
        ], dtype=int)
        # T = k * omega^2. Track sqrt(T) to avoid requiring a second thrust calibration.
        limits = self.model.actuator_ctrlrange[self._rotor_actuator_ids]
        limited = self.model.actuator_ctrllimited[self._rotor_actuator_ids]
        self._rotor_min = np.where(limited, np.maximum(0., limits[:, 0]), 0.)
        self._rotor_max = np.where(limited, limits[:, 1], np.inf)
        self.stop_flight()

    @staticmethod
    def _vector(values: Iterable[float], size: int, label: str) -> np.ndarray:
        """Convert a command vector without silently truncating malformed input."""
        vector = np.asarray(tuple(values), dtype=float)
        if vector.shape != (size,):
            raise ValueError(f'{label} must contain exactly {size} values')
        if not np.all(np.isfinite(vector)):
            raise ValueError(f'{label} must contain only finite values')
        return vector

    def _id(self, object_type, name: str) -> int:
        object_id = mujoco.mj_name2id(self.model, object_type, name)
        if object_id < 0:
            raise ValueError(f'MuJoCo model is missing required name: {name}')
        return int(object_id)

    def _sensor_data(self, sensor_name: str, expected_size: int) -> np.ndarray:
        sensor_id = self._sensor_ids[sensor_name]
        size = int(self.model.sensor_dim[sensor_id])
        if size != expected_size:
            raise ValueError(
                f'MuJoCo sensor {sensor_name} has size {size}, expected {expected_size}')
        address = int(self.model.sensor_adr[sensor_id])
        return self.data.sensordata[address:address + size].copy()

    def _clip_and_set(self, actuator_names: Iterable[str], values: Iterable[float]) -> None:
        names = tuple(actuator_names)
        command = self._vector(values, len(names), 'actuator command')
        for name, value in zip(names, command):
            actuator_id = self._actuator_ids[name]
            if self.model.actuator_ctrllimited[actuator_id]:
                low, high = self.model.actuator_ctrlrange[actuator_id]
                value = np.clip(value, low, high)
            self.data.ctrl[actuator_id] = float(value)

    def apply_flight_command(
            self, rotor_thrust: Iterable[float], servo_angle: Iterable[float]) -> None:
        thrust = self._vector(rotor_thrust, len(self._rotor_actuator_ids), 'rotor thrust')
        self._clip_and_set(self._rotor_servos, servo_angle)
        self._target_speed = np.sqrt(np.clip(thrust, self._rotor_min, self._rotor_max))

    def stop_flight(self) -> None:
        # Preserve immediate watchdog cutoff to the MJCF idle limit, including on restart.
        self._rotor_speed = np.sqrt(self._rotor_min)
        self._target_speed = self._rotor_speed.copy()
        self.data.ctrl[self._rotor_actuator_ids] = self._rotor_min

    def step(self) -> None:
        # Advance each motor on simulation time, even between flight commands.
        delta = self._target_speed - self._rotor_speed
        self._rotor_speed += np.where(delta > 0., self._gain_up, self._gain_down) * delta
        self.data.ctrl[self._rotor_actuator_ids] = np.square(self._rotor_speed)
        mujoco.mj_step(self.model, self.data)

    def thrust_ratio(self) -> float:
        """Rotor effort relative to the thrust supporting the actual simulated mass."""
        total = np.sum(self.data.actuator_force[self._rotor_actuator_ids])
        return float(total / max(self._hover_force, 1e-6))


class MuJoCoPlant(FlightPlant):
    """Owns MuJoCo state; contains no ROS-specific behavior."""

    def __init__(self, model_path: str, timestep: float, initial_base_position: Iterable[float],
                 initial_joint_position: Iterable[float], *,
                 tau_up_s: float = DEFAULT_TAU_UP_S, tau_down_s: float = DEFAULT_TAU_DOWN_S,
                 flexible_mount: bool = True, mount_stiffness_scale: float = 1.,
                 mount_damping_scale: float = 1.):
        base_position = self._vector(initial_base_position, 3, 'initial base position')
        joint_position = self._vector(initial_joint_position, len(ARM_JOINTS),
                                      'initial joint position')
        if not np.isfinite(mount_stiffness_scale) or mount_stiffness_scale <= 0.:
            raise ValueError('mount stiffness scale must be finite and positive')
        if not np.isfinite(mount_damping_scale) or mount_damping_scale < 0.:
            raise ValueError('mount damping scale must be finite and non-negative')
        self._flexible_mount = flexible_mount
        if flexible_mount:
            self.model = mujoco.MjModel.from_xml_path(model_path)
            ids = [self._id(mujoco.mjtObj.mjOBJ_JOINT, name) for name in MOUNT_JOINTS]
            self._mount_qpos = self.model.jnt_qposadr[ids]
            self._mount_qvel = self.model.jnt_dofadr[ids]
            self.model.jnt_stiffness[ids] *= mount_stiffness_scale
            self.model.dof_damping[self._mount_qvel] *= mount_damping_scale
        else:
            # Weld the mount at compile time without adding stiff numerical modes.
            spec = mujoco.MjSpec.from_file(model_path)
            for name in MOUNT_JOINTS:
                spec.delete(spec.joint(name))
            self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self._gravity_data = mujoco.MjData(self.model)
        self._mass_matrix = np.empty((self.model.nv, self.model.nv))
        self._base_id = self._id(mujoco.mjtObj.mjOBJ_JOINT, BASE_JOINT)
        self._joint_ids = {name: self._id(mujoco.mjtObj.mjOBJ_JOINT, name) for name in ARM_JOINTS}
        self._tilt_ids = {
            name: self._id(mujoco.mjtObj.mjOBJ_JOINT, name) for name in ROTOR_TILT_JOINTS
        }
        self._actuator_ids = {
            name: self._id(mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for group in ACTUATORS.values() for name in group
        }
        self._sensor_ids = {
            name: self._id(mujoco.mjtObj.mjOBJ_SENSOR, name)
            for group in SENSORS.values() for name in group
        }
        marker_id = self._id(mujoco.mjtObj.mjOBJ_BODY, TARGET_MARKER_BODY)
        self._marker_mocap_id = int(self.model.body_mocapid[marker_id])
        self._joint_qpos_addresses = np.asarray(
            [self._qpos_address(name) for name in ARM_JOINTS], dtype=int)
        self._joint_qvel_addresses = np.asarray(
            [self._qvel_address(name) for name in ARM_JOINTS], dtype=int)
        self._tilt_qpos_addresses = np.asarray([
            self.model.jnt_qposadr[joint_id] for joint_id in self._tilt_ids.values()
        ], dtype=int)
        self._setup_flight('base', ACTUATORS['rotors'], ACTUATORS['rotor_servos'],
                           timestep, tau_up_s, tau_down_s)
        self._arm_actuator_ids = np.asarray([
            self._actuator_ids[name] for name in ACTUATORS['arm']
        ], dtype=int)

        base_qpos = int(self.model.jnt_qposadr[self._base_id])
        self.data.qpos[base_qpos:base_qpos + 3] = base_position
        self.data.qpos[base_qpos + 3:base_qpos + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qpos[self._joint_qpos_addresses] = joint_position
        mujoco.mj_forward(self.model, self.data)

    def _qpos_address(self, joint_name: str) -> int:
        return int(self.model.jnt_qposadr[self._joint_ids[joint_name]])

    def _qvel_address(self, joint_name: str) -> int:
        return int(self.model.jnt_dofadr[self._joint_ids[joint_name]])

    def apply_arm_command(self, joint_position: Iterable[float], joint_velocity: Iterable[float],
                          joint_kp: Iterable[float], joint_kd: Iterable[float],
                          effort_feedforward: Iterable[float]) -> None:
        joint_count = len(ARM_JOINTS)
        q_des = self._vector(joint_position, joint_count, 'desired joint position')
        dq_des = self._vector(joint_velocity, joint_count, 'desired joint velocity')
        kp = self._vector(joint_kp, joint_count, 'joint kp')
        kd = self._vector(joint_kd, joint_count, 'joint kd')
        feedforward = self._vector(effort_feedforward, joint_count, 'joint feedforward')
        q = self.data.qpos[self._joint_qpos_addresses]
        dq = self.data.qvel[self._joint_qvel_addresses]
        effort = kp * (q_des - q) + kd * (dq_des - dq) + feedforward
        self._clip_and_set(ACTUATORS['arm'], effort)

    def stop_arm(self) -> None:
        self._clip_and_set(ACTUATORS['arm'], np.zeros(len(ACTUATORS['arm'])))

    def set_target_marker(
            self, position: Iterable[float], quaternion_wxyz: Iterable[float]) -> None:
        if self._marker_mocap_id < 0:
            return
        marker_position = self._vector(position, 3, 'target marker position')
        quaternion = self._vector(quaternion_wxyz, 4, 'target marker quaternion')
        norm = np.linalg.norm(quaternion)
        if norm <= 1e-12:
            raise ValueError('target marker quaternion must have non-zero norm')
        self.data.mocap_pos[self._marker_mocap_id] = marker_position
        self.data.mocap_quat[self._marker_mocap_id] = quaternion / norm

    def mount_state(self) -> tuple[np.ndarray, np.ndarray]:
        """Passive deflection and rate in roll/pitch order, separate from the arm encoders."""
        if not self._flexible_mount:
            return np.zeros(len(MOUNT_JOINTS)), np.zeros(len(MOUNT_JOINTS))
        return self.data.qpos[self._mount_qpos], self.data.qvel[self._mount_qvel]

    def navigation_sensors(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Read site specific force, body rate and antenna position for the last step."""
        accel, gyro, antenna = SENSORS['navigation']
        return (self._sensor_data(accel, 3), self._sensor_data(gyro, 3),
                self._sensor_data(antenna, 3))

    def snapshot(self) -> PlantSnapshot:
        base_qpos = int(self.model.jnt_qposadr[self._base_id])
        base_qvel = int(self.model.jnt_dofadr[self._base_id])
        torque_meas = np.asarray([
            self._sensor_data(name, 1)[0] for name in SENSORS['arm_torque']])
        if hasattr(self.data, 'qM'):
            mujoco.mj_fullM(self.model, self._mass_matrix, self.data.qM)
        else:
            # Newer bindings take MjData directly and no longer expose qM.
            mujoco.mj_fullM(self.model, self.data, self._mass_matrix)
        torque_dyn = (
            self._mass_matrix @ self.data.qacc + self.data.qfrc_bias
        )[self._joint_qvel_addresses].copy()

        # Evaluate gravity on separate data so logging cannot alter the plant.
        self._gravity_data.qpos[:] = self.data.qpos
        self._gravity_data.qvel[:] = 0.0
        self._gravity_data.qacc[:] = 0.0
        mujoco.mj_forward(self.model, self._gravity_data)
        torque_grav = self._gravity_data.qfrc_bias[
            self._joint_qvel_addresses].copy()
        return PlantSnapshot(
            base_position=self.data.qpos[base_qpos:base_qpos + 3].copy(),
            base_quaternion=self.data.qpos[base_qpos + 3:base_qpos + 7].copy(),
            base_linear_velocity=self.data.qvel[base_qvel:base_qvel + 3].copy(),
            base_angular_velocity=self.data.qvel[base_qvel + 3:base_qvel + 6].copy(),
            joint_position=self.data.qpos[self._joint_qpos_addresses].copy(),
            joint_velocity=self.data.qvel[self._joint_qvel_addresses].copy(),
            rotor_tilt=self.data.qpos[self._tilt_qpos_addresses].copy(),
            rotor_thrust=self.data.actuator_force[self._rotor_actuator_ids].copy(),
            joint_torque_meas=torque_meas,
            joint_torque_dyn=torque_dyn,
            joint_torque_grav=torque_grav,
            joint_torque_command=self.data.ctrl[self._arm_actuator_ids].copy(),
            tcp_position=self._sensor_data(SENSORS['tcp_position'][0], 3),
            tcp_quaternion=self._sensor_data(SENSORS['tcp_orientation'][0], 4),
        )
