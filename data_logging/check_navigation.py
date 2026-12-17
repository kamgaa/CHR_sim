"""Compare controller input, IMU and truth in a ROS 2 sqlite3 simulation bag."""

import argparse
from collections import Counter
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def vector(v):
    return (v.x, v.y, v.z)


def heading(q):
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def wrap_degrees(radians):
    return np.rad2deg(np.arctan2(np.sin(radians), np.cos(radians)))


def rms(values):
    return np.sqrt(np.mean(values**2, axis=0))


def check(path: Path, skip_s: float):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types()}
    state, truth, imu_yaw = {}, {}, {}
    fixes = Counter()
    rates = {'/chr/imu/raw': [], '/chr/imu/filtered': []}
    commands = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/chr/actuator/palletrone':
            commands += 1
        if topic not in rates and topic not in ('/chr/state', '/chr/ground_truth', '/chr/rtk/fix'):
            continue
        msg = deserialize_message(data, types[topic])
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if topic in rates:
            rates[topic].append(vector(msg.angular_velocity))
            if topic == '/chr/imu/filtered':
                imu_yaw[stamp] = heading(msg.orientation)
        elif topic == '/chr/rtk/fix':
            fixes['received'] += 1
            fixes['fused'] += int(msg.fused)
            fixes['no_fix'] += int(msg.status == msg.NO_FIX)
            fixes['float'] += int(msg.status == msg.RTK_FLOAT)
        else:
            target = state if topic == '/chr/state' else truth
            target[stamp] = (*vector(msg.base_pose.position), *vector(msg.base_twist.linear),
                             heading(msg.base_pose.orientation), *vector(msg.base_twist.angular))

    stamps = sorted(state.keys() & truth.keys())
    if not stamps:
        raise ValueError('no /chr/state and /chr/ground_truth pairs with matching stamps')
    stamps = [t for t in stamps if t - stamps[0] >= skip_s * 1e9]
    if not stamps:
        raise ValueError('bag shorter than the requested settling period')
    actual = np.array([truth[t] for t in stamps])
    error = np.array([state[t] for t in stamps]) - actual
    if not np.isfinite(error).all():
        raise ValueError('non-finite navigation error')
    print(f'{len(stamps)} paired states over {(stamps[-1]-stamps[0])*1e-9:.2f} s '
          f'after skipping {skip_s:g} s')
    print('Position RMSE XYZ (m)', rms(error[:, :3]))
    print('3D position RMSE (m)', rms(np.linalg.norm(error[:, :3], axis=1)))
    print('Velocity RMSE XYZ (m/s)', rms(error[:, 3:6]))
    yaw_error = wrap_degrees(error[:, 6])
    print('Yaw RMSE / final error (deg)', rms(yaw_error), yaw_error[-1])
    print('Body rate RMSE (rad/s)', rms(error[:, 7:]))
    print('Truth min / max XYZ (m)', actual[:, :3].min(axis=0), actual[:, :3].max(axis=0))
    matches = [state[t][6] - imu_yaw[t] for t in stamps if t in imu_yaw]
    if matches:
        print('Maximum state vs IMU yaw difference (deg)', max(abs(wrap_degrees(matches))))
    for topic, samples in rates.items():
        if len(samples) > 1:
            print(topic, 'gyro first-difference RMS (rad/s)', rms(np.diff(samples, axis=0)))
    print('Whole bag RTK counts', dict(fixes), 'flight commands', commands)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--skip-s', type=float, default=2., help='settling time for state errors')
    args = parser.parse_args()
    check(args.bag, args.skip_s)
