# chr_mujoco

`MuJoCoPlant` owns the model and advances physics. `ActuatorInterface` validates
ROS commands and enforces timeouts. `state_interface` converts snapshots into ROS
messages. `simulator_node` schedules these operations and optionally renders
through the passive viewer.

The node publishes `/chr/state`, `/chr/ground_truth` and `/joint_states`.
Each rotor tracks the square root of its clamped thrust demand with a first-order
speed response. The plant applies the square of this state to the thrust and
reaction torque at each physics step. State messages report the resulting thrust.
The default time constants in `config/simulator.yaml` come from the
[PX4 Gazebo X500](https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500/model.sdf).
See the [simulation guide](../SENSORS_KO.md) for tuning and comparison runs.

When commands expire, the flight watchdog resets the rotor states to the MJCF
minimum (0.5 N per rotor). The arm watchdog sets arm torque to zero.
