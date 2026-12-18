# data_logging

`simulation.launch.py` records the CHR topics automatically. Each run creates a
timestamped bag under `~/Desktop/chr_sim_ws/src/data_logging/bags` unless
`bag_directory` is specified. The terminal runner
`ros2 run bringup teleop_terminal --record` records to `./bags`.

To see the passive mount angles in degrees, run
`MPLBACKEND=Qt5Agg python3 -s src/CHR_sim/data_logging/plot_mount.py` in a second sourced terminal
at the workspace root. The live view uses the last eight seconds of
`/chr/arm_mount` (JointState, roll and pitch). The recorded positions remain
in radians and the rates in rad/s. See [the mount guide](../SENSORS_KO.md).

After stopping the simulation, open a new terminal and convert the bag:

```bash
cd ~/phalanx_ws
source install/setup.bash
python3 src/CHR_sim/data_logging/check_navigation.py bags/rosbag2_YYYY_MM_DD-HH_MM_SS/
python3 src/CHR_sim/data_logging/rosbag_to_csv.py bags/rosbag2_YYYY_MM_DD-HH_MM_SS/
```

The CSV is created inside the bag directory as
`rosbag2_YYYY_MM_DD-HH_MM_SS/rosbag2_YYYY_MM_DD-HH_MM_SS.csv`. In MATLAB,
run `matlab/chr_bag_plot.m` and select that CSV file. Three dashboards are
created in order: Palletrone flight control, arm control, and CHR whole-body/TCP
control. The plots include PX4-calibrated PWM, DOB and nominal/final torque,
four arm torque definitions, absolute TCP sensor tracking, and DLS diagnostics.
Motor output is shown as 0--100% throttle using the firmware's 1100--1900 us
normalization range; the current firmware safety clamp therefore appears at 80%.
