# chr_description

`chr` means **cone harvest robot**: a four-tilting-rotor Palletrone with the
three-command-coordinate harvesting arm on a compliant mount underneath.

## Model composition

- `scene.xml`: visualization defaults and the complete scene entry point.
- `chr.xml`: physics options, assets, actuators and composition root.
- `palletrone.xml`: free base, four diagonal tilt joints, rotor sites, CAD visuals
  and lightweight primitive collision geometry.
- `arm.xml`: original cone harvester CAD, inertial data and joints J1--J3. The
  original fourth wrist joint is fixed because the CHR
  command vector contains three arm coordinates.

The Palletrone `BODY.stl` and `PROP.stl` meshes retain the original TPAM metre
scale and X-configuration transforms. All arm meshes are copied without geometric
modification from `cone_harvester_sim`. The attachment transform is the
`arm_mount` body in `chr.xml`; it is currently `(-0.10, 0, -0.13) m` in the
Palletrone body frame, so the arm is shifted 10 cm along body -X and remains
immediately below the BODY mesh. Two passive hinges at the same pivot account for
roll and pitch flex under load. Their spring and damping values are simulation
assumptions. The IK chain in `chr_controller/src/chr_dynamics_library.cpp` uses
the nominal transform at zero deflection. The two axes are absent when the ROS
plant compiles the rigid variant using `mujoco.MjSpec` (tested with 3.17.0).

The visible robot palette is black structure, white printed/housing parts and
orange propellers/TCP. The desired TCP marker is a blue position sphere plus an
arrow along the desired TCP frame's local +Z axis.

Frames use MuJoCo conventions: right-handed world with +Z up, free-body
quaternion `(w,x,y,z)`, positions in metres, angles in radians, forces in newtons.
