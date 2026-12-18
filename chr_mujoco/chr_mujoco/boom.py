"""Underbody XM430 bracket. Distances from the Y hinge are in metres."""
import math
from pathlib import Path

import mujoco as mj
import numpy as np

GRIP_X = 1.5
WEIGHT_X = -1.2
LIMIT = math.radians(15.)
# XM430-W350, 12 V stall torque. Not a continuous torque rating.
TORQUE = 4.1
# At level attitude the moving assembly needs this holding moment at q=0.
HOLD_NM = 2.20184595
# Vertical first moment of the gripper about the pitch axis times g.
HOLD_SIN_NM = .856 * .04272 * 9.81
_G = mj.mjtGeom
BLACK = (.105, .139, .167)
FRAME = (.30, .39, .46)
METAL = (.65, .71, .75)
AMBER = (1., .415, .084)
DARK = (.15, .185, .21)
WHITE = (.87, .9, .91)


def _shape(body, kind, pos, size, color, **kw):
    return body.add_geom(type=kind, pos=pos, size=size, rgba=(*color, 1.),
                         contype=0, conaffinity=0, group=2, **kw)


def _cyl(b, p, r, length, color, axis=(1, 0, 0)):
    _shape(b, _G.mjGEOM_CYLINDER, p, [r, length/2, 0], color, zaxis=axis)


def _box(b, p, dims, color):
    _shape(b, _G.mjGEOM_BOX, p, np.array(dims)*.5, color)


def _hit(b, name, kind, p, size, **kw):
    b.add_geom(name=name, type=kind, pos=p, size=size, group=3, contype=2,
               conaffinity=1, friction=[.75, .01, .001], rgba=[0, .6, .6, .2], **kw)


def _box_inertia(mass, dims):
    a = np.square(dims)
    return (a.sum() - a) * mass / 12.


def _fixed_mount(b):
    # Servo housing extends upwards from its output centre to the dock.
    _cyl(b, (0, 0, .0375), .0315, .006, FRAME, (0, 0, 1))
    _cyl(b, (0, 0, .0345), .022, .002, METAL, (0, 0, 1))
    _box(b, (0, 0, .01125), (.0285, .031, .0465), BLACK)
    _box(b, (0, 0, .014), (.0288, .0314, .024), FRAME)
    _box(b, (0, 0, .0275), (.0289, .0318, .002), DARK)
    for sign in (-1, 1):
        y = sign * .016
        _box(b, (0, y, .023), (.024, .001, .013), BLACK)
        _box(b, (0, y*1.04, .024), (.017, .0005, .003), METAL)
        _box(b, (0, y*1.04, .02), (.011, .0005, .001), AMBER)
        _cyl(b, (0, y, 0), .012, .004, METAL, (0, 1, 0))
        for x in (-.011, .011):
            _cyl(b, (x, y, .031), .00145, .002, METAL, (0, 1, 0))
        for x in (-.019, .019):
            _cyl(b, (x, y, .034), .0025, .0025, DARK, (0, 0, 1))


def _bracket(b):
    # Two cheek plates bridge the output horn and passive bearing.
    for sign in (-1, 1):
        y = sign * .020
        _box(b, (0, y, 0), (.099, .004, .016), FRAME)
        _cyl(b, (0, y, 0), .013, .0043, FRAME, (0, 1, 0))
        _cyl(b, (0, sign*.0225, 0), .0105, .002, AMBER, (0, 1, 0))
        _cyl(b, (0, sign*.024, 0), .0065, .0015, BLACK, (0, 1, 0))
        _cyl(b, (0, sign*.025, 0), .0033, .0015, METAL, (0, 1, 0))
        for i in range(6):
            a = math.pi*i/3.
            _cyl(b, (.0085*math.cos(a), sign*.024, .0085*math.sin(a)),
                 .0011, .0013, BLACK, (0, 1, 0))
        x = sign*.0425
        _box(b, (x, 0, 0), (.029, .036, .026), DARK)
        _box(b, (x, 0, .012), (.03, .037, .004), FRAME)
        _cyl(b, (sign*.059, 0, 0), .012, .005, AMBER)
        for side in (-1, 1):
            for dx in (-.008, .008):
                _cyl(b, (x+dx, side*.022, 0), .002, .002, METAL, (0, 1, 0))


def add_boom(spec, mesh_path):
    dock = np.array(spec.site('arm_dock_ref').pos)
    pivot = dock - [0., 0., .0405]
    case = spec.body('airframe').add_body(
        name='xm430_case', pos=pivot, mass=.082+.030, ipos=[0., 0., .018],
        inertia=_box_inertia(.112, [.035, .038, .054]), explicitinertial=True)
    _fixed_mount(case)
    hub = case.add_body(name='xm430_bracket', mass=.085, ipos=[0., 0., 0.],
                        inertia=_box_inertia(.085, [.105, .044, .023]), explicitinertial=True)
    hub.add_joint(name='xm430_pitch', type=mj.mjtJoint.mjJNT_HINGE, axis=[0., 1., 0.],
                  limited=True, range=[-LIMIT, LIMIT], damping=.2, armature=.0002)
    _bracket(hub)

    for name, end in (('front', GRIP_X), ('rear', WEIGHT_X)):
        start = math.copysign(.04, end)
        length = abs(end - start)
        # Carbon tube, 20 mm OD, 18 mm ID, assumed 1600 kg/m^3.
        mass = length * np.pi * (.01**2 - .009**2) * 1600
        ix = mass*(.01**2 + .009**2)/2
        iy = mass*length**2/12 + ix/2
        tube = hub.add_body(name='boom_'+name, pos=[(start+end)/2, 0, 0],
                            mass=mass, ipos=[0, 0, 0], inertia=[ix, iy, iy], explicitinertial=True)
        _cyl(tube, (0, 0, 0), .010, length, BLACK)
        _hit(tube, 'boom_'+name+'_contact', _G.mjGEOM_CAPSULE,
             [0, 0, 0], [.01, length/2-.01, 0], zaxis=[1., 0., 0.])
        _cyl(hub, (end - math.copysign(.048, end), 0, 0), .012, .023, FRAME)
        _cyl(hub, (end - math.copysign(.061, end), 0, 0), .012, .005, AMBER)

    weight = hub.add_body(name='counterweight', pos=[WEIGHT_X, 0., 0.], mass=1.,
                          ipos=[0, 0, 0], inertia=[.000288, .00062533, .00062533],
                          explicitinertial=True)
    _cyl(weight, (0, 0, 0), .024, .076, DARK)
    for x in [-.031, .031]:
        _cyl(weight, (x, 0, 0), .0243, .005, AMBER)
    _cyl(weight, (-.038, 0, 0), .018, .002, METAL)
    _hit(weight, 'weight_contact', _G.mjGEOM_CYLINDER, [0, 0, 0], [.0243, .039, 0],
         zaxis=[1., 0., 0.])
    spec.add_mesh(name='gripper_mesh', file=str(Path(mesh_path).resolve()), scale=[.001]*3)
    # Local +Z (tool direction) along +X and local -Y up.
    grip = hub.add_body(name='gripper', pos=[GRIP_X, 0., 0.], quat=[.5, -.5, .5, -.5],
                        mass=.856, ipos=[-.00062, -.04272, .11889],
                        fullinertia=[.02161, .01623, .00887, 0, .00003, .00284],
                        explicitinertial=True)
    _cyl(hub, (GRIP_X-.006, 0, 0), .016, .063, DARK)
    _cyl(hub, (GRIP_X+.021, 0, 0), .029, .007, FRAME)
    _shape(grip, _G.mjGEOM_MESH, [0, 0, 0], [0, 0, 0], WHITE, meshname='gripper_mesh')
    _hit(grip, 'gripper_contact', _G.mjGEOM_MESH, [0, 0, 0], [0, 0, 0], meshname='gripper_mesh')
    grip.add_site(name='gripper_tip', pos=[0, 0, .25], size=[.004, 0, 0], group=4)

    spec.add_actuator(name='xm430', target='xm430_pitch', trntype=mj.mjtTrn.mjTRN_JOINT,
                      ctrllimited=True, ctrlrange=[-TORQUE, TORQUE], forcelimited=True,
                      forcerange=[-TORQUE, TORQUE])
    for key in spec.keys:
        key.qpos = [*key.qpos, 0.]
        ctrl = list(key.ctrl)
        if key.name == 'hover':
            # Neutral static trim, in the model's FL FR RL RR order.
            radius_xy = .38 / math.sqrt(2)
            for i in range(4):
                x = 1 if i < 2 else -1
                y = 1 if i % 2 == 0 else -1
                ctrl[i] = 5.1327936958 * 9.81 / 4 * (
                    1 + (x * .04372845 + y * .00010340) / radius_xy)
        key.ctrl = [*ctrl, -HOLD_NM]


class BoomServo:
    """Standalone local position loop. It only reads its own hinge encoder."""

    def __init__(self, model, data):
        self._joint = data.joint('xm430_pitch')
        self._drive = data.actuator('xm430')
        self._dt = model.opt.timestep
        self.goal = self.reference = self._speed = 0.

    def set_degrees(self, value):
        if not math.isfinite(value):
            raise ValueError('non-finite XM430 angle')
        self.goal = max(-LIMIT, min(LIMIT, math.radians(value)))
        return math.degrees(self.goal)

    def update(self):
        dt = self._dt
        q, qd = self._joint.qpos[0], self._joint.qvel[0]
        # Bound both velocity and acceleration of the local reference.
        vmax, amax = math.radians(5.), math.radians(10.)
        v = max(-vmax, min(vmax, 3.0 * (self.goal - self.reference)))
        self._speed += max(-amax*dt, min(amax*dt, v-self._speed))
        self.reference += dt * self._speed
        bias = HOLD_NM * math.cos(q) + HOLD_SIN_NM * math.sin(q)
        torque = 110.*(self.reference - q) - 9.*qd - bias
        self._drive.ctrl[0] = max(-TORQUE, min(TORQUE, torque))

    def read(self):
        return (float(self._joint.qpos[0]), float(self._joint.qvel[0]),
                float(self._drive.force[0]))
