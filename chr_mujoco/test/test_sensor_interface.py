"""Use the installed scene, ROS messages and the same code as the simulator."""

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import numpy as np
from pathlib import Path

from chr_msgs.msg import RtkFix
from chr_mujoco.mujoco_plant import MuJoCoPlant
from chr_mujoco.navigation import Navigation
from chr_mujoco.sensors import SensorConfig
from chr_mujoco.state_interface import make_chr_state, make_imu, make_rtk, with_navigation


def test_real_scene_to_controller_message():
    model = Path(get_package_share_directory('chr_description')) / 'mujoco/scene.xml'
    p0 = [0., 0., 1.2]
    plant = MuJoCoPlant(str(model), .002, p0, [0., 0., 0.])
    nav = Navigation(SensorConfig(initial_yaw_rad=0.2), .002, p0, plant.model.opt.gravity)
    for k in range(41):
        plant.apply_flight_command([14.41] * 4, [0.] * 4)
        plant.step()
        force, rate, antenna = plant.navigation_sensors()
        if k == 0:
            np.testing.assert_allclose(antenna, p0)
            np.testing.assert_allclose(rate, np.zeros(3), atol=1e-12)
            # Verify the IMU frame, gravity sign and the chosen integration epoch.
            np.testing.assert_allclose(force + plant.model.opt.gravity,
                                       plant.data.qacc[:3], atol=1e-9)
        stamp = Time(nanosec=k * 2000000)
        imu, fix, fused = nav.step(force, rate, antenna, stamp)
    rtk = make_rtk(fix, fused)
    assert rtk.header.stamp.nanosec == 0
    assert rtk.status == RtkFix.RTK_FIXED and rtk.fused
    assert make_imu(imu.raw, nav.imu.raw_variance, stamp).orientation_covariance[0] == -1.
    filtered = make_imu(imu.filtered, nav.imu.filtered_variance, stamp, imu.attitude)
    np.testing.assert_allclose(filtered.angular_velocity_covariance[::4],
                               nav.imu.filtered_variance[3:])

    truth = plant.snapshot()
    estimate = with_navigation(truth, nav.current, imu)
    assert not np.array_equal(estimate.base_position, truth.base_position)
    assert not np.array_equal(estimate.base_quaternion, truth.base_quaternion)
    assert not np.array_equal(estimate.base_linear_velocity, truth.base_linear_velocity)
    assert not np.array_equal(estimate.base_angular_velocity, truth.base_angular_velocity)
    message = make_chr_state(estimate, stamp)
    assert message.base_pose.position.x == nav.current.position[0]
    assert message.base_pose.orientation.z == nav.current.quaternion[3]
    assert message.base_twist.linear.z == nav.current.velocity[2]
    assert message.base_twist.angular.z == imu.filtered[5] - nav.current.gyro_bias[2]
    np.testing.assert_array_equal(message.joint_position, truth.joint_position)
