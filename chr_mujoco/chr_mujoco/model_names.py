"""MJCF names used by the simulator interface."""

BASE_JOINT = 'base_free'
TARGET_MARKER_BODY = 'desired_tcp_marker'

MOUNT_JOINTS = ('mount_roll', 'mount_pitch')
ARM_JOINTS = ('J1', 'J2', 'J3')
ROTOR_TILT_JOINTS = tuple(f'rotor_{i}_tilt_joint' for i in range(4))

ACTUATORS = {
    'rotors': tuple(f'rotor_{i}_act' for i in range(4)),
    'rotor_servos': tuple(f'rotor_{i}_tilt_act' for i in range(4)),
    'arm': ('J1_act', 'J2_act', 'J3_act'),
}

SENSORS = {
    'navigation': ('base_accel', 'base_gyro', 'rtk_antenna'),
    'arm_torque': tuple(f'J{i}_torque_sensor' for i in range(1, 4)),
    'tcp_position': ('tcp_position_sensor',),
    'tcp_orientation': ('tcp_orientation_sensor',),
}
