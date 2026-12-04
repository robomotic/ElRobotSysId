"""Shared MuJoCo helpers for the ElRobot follower (issue #2): load the norma-core URDF, convert servo ticks to joint
angles with the same mapping as the safety model (src/safety.rs), gravity torques.

Needs `mujoco` (3.x) and numpy. Runs on the laptop (MuJoCo is not installed on the Pi).

ELROBOT_MJCF=<path> uses a MuJoCo model (MJCF) of the same arm instead of the URDF, e.g. a simulator's model with
other masses: only its bodies (masses, inertias, frames) count. ELROBOT_MODEL_NAME names the model in what the fitters
write to servo_params.toml (`source`), e.g. its repository and commit; the default is the model file's name.
"""
import os
import tempfile

import mujoco
import numpy as np

URDF = os.path.expanduser(os.environ.get(
    "ELROBOT_URDF", "~/DevOps/norma-core/hardware/elrobot/simulation/elrobot_follower.urdf"))
MJCF = os.path.expanduser(os.environ.get("ELROBOT_MJCF", "")) or None
MODEL_NAME = os.environ.get("ELROBOT_MODEL_NAME") or os.path.basename(MJCF or URDF)
TICKS_PER_REV = 4096.0
RAD_PER_TICK = 2 * np.pi / TICKS_PER_REV
# The calibration lives in sysid_safety.toml (issue #5); these are SafetyConfig::default()'s values, used only when
# the file is missing a key: sign +1, zeros from the station viewer mapping matched at level (2026-11-21).
ZERO = [2050.3, 2053.0, 2051.3, 2053.0, 1842.7, 1924.5, 2198.6]
SIGN = [1.0] * 7
RANGE_MIN = [1087, 1004, 935, 900, 141, 1040, 134, 1237]
RANGE_MAX = [3009, 3092, 3161, 3196, 3955, 3056, 3962, 2859]
try:
    import params_file as _pf
    _cal = _pf.calibration()
    ZERO = [float(z) for z in (_cal.get("zero") or ZERO)]
    SIGN = [float(x) for x in (_cal.get("sign") or SIGN)]
    RANGE_MIN = list(_cal.get("range_min") or RANGE_MIN)
    RANGE_MAX = list(_cal.get("range_max") or RANGE_MAX)
except (ImportError, OSError, ValueError):
    pass
JOINTS = ["rev_motor_0%d" % (i + 1) for i in range(7)]


def load_model(urdf=URDF, mjcf=MJCF):
    """The URDF as a MuJoCo model (meshes from its assets folder); the MJCF instead when one is given."""
    if mjcf:
        return load_mjcf(mjcf)
    u = open(urdf).read().replace('filename="assets/', 'filename="')
    u = u.replace(
        '<robot name="Elrobot" >',
        '<robot name="Elrobot"><mujoco><compiler meshdir="%s" balanceinertia="true" boundmass="0.001" '
        'boundinertia="1e-8" fusestatic="false"/></mujoco>' % os.path.join(os.path.dirname(urdf), "assets"),
        1,
    )
    f = tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False)
    try:
        f.write(u)
        f.close()
        return mujoco.MjModel.from_xml_path(f.name)
    finally:
        os.unlink(f.name)


def load_mjcf(path):
    """An MJCF model of the arm, reduced to what the URDF model has: its actuators and equality constraints (e.g. a
    gripper coupling) are switched off and its joints' friction, armature and damping set to 0, as the URDF has none
    (ArmSim sets the servo joints' own). The joints must carry the URDF's names, axes and zero pose."""
    m = mujoco.MjModel.from_xml_path(path)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_ACTUATION
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_EQUALITY
    m.dof_frictionloss[:] = 0
    m.dof_armature[:] = 0
    m.dof_damping[:] = 0
    return m


def ticks_to_q(ticks):
    return np.array([SIGN[i] * (ticks[i] - ZERO[i]) * RAD_PER_TICK for i in range(7)])


def q_to_ticks(q):
    return np.array([q[i] / (SIGN[i] * RAD_PER_TICK) + ZERO[i] for i in range(7)])


class Arm:
    """Model + data with joint addresses."""

    def __init__(self, urdf=URDF, mjcf=MJCF):
        self.m = load_model(urdf, mjcf)
        # The URDF's meshes overlap (base <-> Joint_01 by 28 mm, gripper parts): contacts would push the joints apart
        # (a 22-tick jump at t = 0). Self-collision is not part of the servo model, so contacts are off.
        self.m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        self.d = mujoco.MjData(self.m)
        self.qadr = np.array([self.m.joint(n).qposadr[0] for n in JOINTS])
        self.dadr = np.array([self.m.joint(n).dofadr[0] for n in JOINTS])

    def set_ticks(self, ticks):
        self.d.qpos[:] = 0
        self.d.qvel[:] = 0
        self.d.qpos[self.qadr] = ticks_to_q(ticks)
        mujoco.mj_forward(self.m, self.d)

    def gravity(self, ticks):
        """Gravity torque (N m) on M1..M7 at a pose in ticks: what the motors must hold (sign: MuJoCo's bias force)."""
        self.set_ticks(ticks)
        return self.d.qfrc_bias[self.dadr].copy()


def read_meta_base(session):
    """base_ticks from a session's meta.toml (M1..M7)."""
    for line in open(os.path.join(session, "meta.toml")):
        if line.startswith("base_ticks"):
            return [int(x) for x in line.split("[", 1)[1].split("]", 1)[0].split(",")]
    raise ValueError("no base_ticks in %s/meta.toml" % session)
