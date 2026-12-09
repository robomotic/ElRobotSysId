#!/usr/bin/env python3
"""Checks that model/ (from tools/make_model.py) is valid and carries the identified parameters.

    python3 tools/test_model.py            (needs mujoco; the replay check needs data/sysid_runs)

1. Loads: both MJCF files and the URDF load in MuJoCo; well-formed XML; every mesh file exists.
2. Values: every joint's damping, armature, friction (+ stiff solref/solimp), range, force limit and actuator match
   servo_params.toml and sysid_safety.toml; the <custom> numerics round-trip.
3. Kinematics/contacts: keyframes inside the joint ranges; no robot self-contact at the keyframes; a world object does
   collide with the robot; the jaws follow M8 through the mimic equalities.
4. Physics: the torque motor saturates at the stall torque; the voltage actuator gives the DC-motor steady speed
   (g V - tau_f)/(g Ke*N + b) and stall torque g V, g = Kt*eta*N/R.
5. Same behaviour as before: held-out replays of M3 and M7 through the generated MJCF match the URDF-based model.
"""
import os
import re
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params_file  # noqa: E402
from make_model import LEVEL, LOAD, MOTORS, RANGE_TOL_TICKS, joint_range_rad, stall_torque  # noqa: E402
from servo_sim import FILE_KEYS, ServoParams  # noqa: E402

MODEL = os.path.join(params_file.REPO, "model")
TORQUE = os.path.join(MODEL, "elrobot_follower_identified_torque.xml")
VOLTAGE = os.path.join(MODEL, "elrobot_follower_identified_voltage.xml")
URDF_OUT = os.path.join(MODEL, "elrobot_follower_identified.urdf")
RUNS = os.path.join(params_file.REPO, "data", "sysid_runs")
_fail = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        _fail.append(what)


def params():
    return {name: ServoParams.from_file(k + 1) for k, name in enumerate(MOTORS)}


def test_load():
    for path in (TORQUE, VOLTAGE, URDF_OUT):
        ET.parse(path)  # well-formed
        m = mujoco.MjModel.from_xml_path(path)
        check(m.njnt >= 8, "%s loads in MuJoCo (%d joints, %d actuators, %d meshes)" % (os.path.basename(path), m.njnt, m.nu, m.nmesh))
    for path in (TORQUE, URDF_OUT):
        text = open(path).read()
        files = set(re.findall(r'(?:file|filename)="([^"]+)"', text))
        base = os.path.join(MODEL, "assets") if path.endswith(".xml") else MODEL
        missing = [f for f in files if not os.path.exists(os.path.join(base, f))]
        check(not missing and files, "%s: all %d mesh files exist (%s)" % (os.path.basename(path), len(files), missing or "none missing"))


def test_values():
    p, cal = params(), params_file.calibration()
    for path, variant in ((TORQUE, "torque"), (VOLTAGE, "voltage")):
        m = mujoco.MjModel.from_xml_path(path)
        bad = []
        for k, name in enumerate(MOTORS):
            pp, j = p[name], m.joint(name)
            d = j.dofadr[0]
            for what, got, want in (("damping", m.dof_damping[d], pp.damping), ("armature", m.dof_armature[d], pp.armature),
                                    ("frictionloss", m.dof_frictionloss[d], pp.static_friction)):
                if abs(got - want) > 1e-6 * max(1, abs(want)):
                    bad.append("%s %s %g != %g" % (name, what, got, want))
            if not np.allclose(m.dof_solref[d], [0.002, 1]) or not np.allclose(m.dof_solimp[d], [0.99, 0.999, 0.001, 0.5, 2]):
                bad.append("%s stiff friction settings" % name)
            if k < 7:
                lo, hi = joint_range_rad(cal, k)
                if not (m.jnt_limited[j.id] and np.allclose(m.jnt_range[j.id], [lo, hi], atol=1e-6)):
                    bad.append("%s range %s != %s" % (name, m.jnt_range[j.id], (lo, hi)))
            a = m.actuator(name)
            t = stall_torque(pp)
            if variant == "torque":
                if not (np.isclose(a.gear[0], 1) and np.allclose(a.ctrlrange, [-t, t], rtol=1e-5)):
                    bad.append("%s motor gear/ctrlrange" % name)
            else:
                g = pp.kt_eta_n / pp.r_ohm
                v = pp.duty_cap * pp.v_bus
                if not (np.isclose(a.gainprm[0], g, rtol=1e-5) and np.isclose(a.biasprm[2], -g * pp.ke_n, rtol=1e-5)
                        and np.allclose(a.ctrlrange, [-v, v], rtol=1e-5)):
                    bad.append("%s voltage actuator %s %s %s" % (name, a.gainprm[0], a.biasprm[:3], a.ctrlrange))
            if not np.allclose(m.jnt_actfrcrange[j.id], [-t, t], rtol=1e-5):
                bad.append("%s actuatorfrcrange %s" % (name, m.jnt_actfrcrange[j.id]))
        check(not bad, "%s: per-joint values match servo_params.toml / sysid_safety.toml%s" % (variant, ": " + "; ".join(bad[:4]) if bad else ""))
        # <custom>: every numeric round-trips
        bad = []
        for k, name in enumerate(MOTORS):
            for key, attr in FILE_KEYS.items():
                got = m.numeric("M%d.%s" % (k + 1, key)).data[0]
                if not np.isclose(got, getattr(p[name], attr), rtol=1e-5, atol=1e-12):
                    bad.append("M%d.%s" % (k + 1, key))
            if k < 7 and not np.isclose(m.numeric("M%d.zero_ticks" % (k + 1)).data[0], cal["zero"][k]):
                bad.append("M%d.zero_ticks" % (k + 1))
        tid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXT, "source")
        src = bytes(m.text_data[m.text_adr[tid]:m.text_adr[tid] + m.text_size[tid]]).decode(errors="replace") if tid >= 0 else ""
        check(not bad and "ElRobotSysId" in src, "%s: %d custom numerics round-trip, source text present%s" % (
            variant, m.nnumeric, ": " + ", ".join(bad[:5]) if bad else ""))
    # URDF: limits and dynamics, mimic kept
    r = ET.parse(URDF_OUT).getroot()
    bad = []
    for k, name in enumerate(MOTORS):
        j = r.find("joint[@name='%s']" % name)
        lim, dyn = j.find("limit"), j.find("dynamics")
        pp = p[name]
        if dyn is None or not np.isclose(float(dyn.get("friction")), pp.static_friction) or not np.isclose(float(dyn.get("damping")), pp.damping):
            bad.append("%s dynamics" % name)
        if not (float(lim.get("effort")) > 0 and float(lim.get("velocity")) > 0):
            bad.append("%s effort/velocity" % name)
        if k < 7 and not np.allclose([float(lim.get("lower")), float(lim.get("upper"))], joint_range_rad(params_file.calibration(), k), atol=1e-5):
            bad.append("%s limits" % name)
    check(not bad and len(r.findall(".//mimic")) == 2, "URDF: dynamics, limits, effort/velocity on all 8 servo joints; mimic kept%s" % (
        ": " + ", ".join(bad) if bad else ""))


def test_servo_config():
    from make_model import CONFIG_KEYS, servo_config
    cfg, runs = servo_config()
    m = mujoco.MjModel.from_xml_path(TORQUE)
    bad = [k for k in CONFIG_KEYS + ["test_acc"] if m.numeric("config.%s" % k).data[0] != cfg[k]]
    tid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXT, "servo_config")
    text = bytes(m.text_data[m.text_adr[tid]:m.text_adr[tid] + m.text_size[tid]]).decode() if tid >= 0 else ""
    head = open(URDF_OUT).read(2000)
    check(not bad and "P 16" in text and "Servo configuration" in head and cfg["p_coef"] == 16 and cfg["max_torque"] == 500,
          "servo configuration of the %d runs embedded (MJCF numerics + text, URDF header): P %d D %d I %d, Max Torque %d, "
          "Torque Limit %d, test Acc %d%s" % (len(runs), cfg["p_coef"], cfg["d_coef"], cfg["i_coef"], cfg["max_torque"],
                                             cfg["torque_limit"], cfg["test_acc"], ": " + ", ".join(bad) if bad else ""))


def test_kinematics_and_contacts():
    m = mujoco.MjModel.from_xml_path(TORQUE)
    d = mujoco.MjData(m)
    for kname in ("level", "load"):
        k = m.key(kname)
        inside = all(m.jnt_range[j][0] - 1e-9 <= k.qpos[m.jnt_qposadr[j]] <= m.jnt_range[j][1] + 1e-9
                     for j in range(m.njnt) if m.jnt_limited[j])
        mujoco.mj_resetDataKeyframe(m, d, k.id)
        mujoco.mj_forward(m, d)
        check(inside and d.ncon == 0, "keyframe %s: inside every joint range, no self-contact (ncon %d)" % (kname, d.ncon))
    # A world object at MuJoCo's default collision bits does touch the robot.
    text = open(TORQUE).read().replace('meshdir="assets"', 'meshdir="%s"' % os.path.join(MODEL, "assets"))
    mujoco.mj_resetDataKeyframe(m, d, m.key("load").id)
    mujoco.mj_forward(m, d)
    gb = m.body("Gripper_Base_v1_1").id
    c = d.xpos[gb] + d.xmat[gb].reshape(3, 3) @ np.array([0, 0.045, 0])
    text = text.replace("<worldbody>", '<worldbody>\n    <geom name="probe" type="sphere" size="0.03" pos="%g %g %g"/>' % tuple(c), 1)
    m2 = mujoco.MjModel.from_xml_string(text)
    d2 = mujoco.MjData(m2)
    mujoco.mj_resetDataKeyframe(m2, d2, m2.key("load").id)
    mujoco.mj_forward(m2, d2)
    probe = m2.geom("probe").id
    hits = sum(1 for i in range(d2.ncon) if probe in (d2.contact[i].geom1, d2.contact[i].geom2))
    check(hits > 0 and hits == d2.ncon, "a world sphere at the gripper collides with the robot (%d contacts, all with it)" % hits)
    # Jaws follow M8 (mimic): set M8 to 0.5 rad, jaws at 0, no gravity, and let the equalities pull them along.
    m.opt.gravity[:] = 0
    d = mujoco.MjData(m)
    j8 = m.joint("rev_motor_08").qposadr[0]
    d.qpos[j8] = 0.5
    for _ in range(2000):
        mujoco.mj_step(m, d)
    q8 = d.qpos[j8]
    q1, q2 = d.qpos[m.joint("rev_motor_08_1").qposadr[0]], d.qpos[m.joint("rev_motor_08_2").qposadr[0]]
    check(abs(q1 / q8 + 0.0115) < 2e-4 and abs(q2 / q8 - 0.0115) < 2e-4,
          "jaws follow M8: %.5f / %.5f m at M8 %.3f rad (ratios %.5f / %.5f, URDF mimic -/+ 0.0115)" % (q1, q2, q8, q1 / q8, q2 / q8))


def test_physics():
    p = params()["rev_motor_07"]
    g = p.kt_eta_n / p.r_ohm
    # Torque motor saturates at the stall torque.
    m = mujoco.MjModel.from_xml_path(TORQUE)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("level").id)
    d.ctrl[m.actuator("rev_motor_07").id] = 100.0
    mujoco.mj_forward(m, d)
    check(np.isclose(d.actuator_force[m.actuator("rev_motor_07").id], stall_torque(p), rtol=1e-5),  # 6 digits in the file
          "torque motor saturates at the stall torque %.3f N m" % stall_torque(p))
    # Voltage actuator, no gravity: steady speed and stall torque from the DC-motor equations.
    m = mujoco.MjModel.from_xml_path(VOLTAGE)
    m.opt.gravity[:] = 0
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("level").id)
    a = m.actuator("rev_motor_07").id
    v = 3.0
    d.ctrl[a] = v
    mujoco.mj_forward(m, d)
    check(np.isclose(d.actuator_force[a], g * v, rtol=1e-6), "voltage actuator at standstill: torque g*V = %.3f N m" % (g * v))
    dof = m.joint("rev_motor_07").dofadr[0]
    for _ in range(1500):
        mujoco.mj_step(m, d)
    w = d.qvel[dof]
    want = (g * v - p.static_friction) / (g * p.ke_n + p.damping)
    check(abs(w - want) / want < 0.03, "voltage actuator steady speed %.3f rad/s (DC motor: %.3f)" % (w, want))


def test_replays_match_the_urdf_model():
    import importlib
    import elrobot_model
    import servo_sim
    from servo_sim import fit_kp, load_csv, replay
    if not os.path.isdir(RUNS):
        print("skip  replays: no data/sysid_runs")
        return
    cases = [(3, "1795433098_none", "1795395590_none"), (7, "1795366217_none", "1795303354_none")]
    for joint, test_run, fit_run in cases:
        log = load_csv(os.path.join(RUNS, test_run), joint)
        par = ServoParams.from_file(joint, kp_duty=fit_kp(load_csv(os.path.join(RUNS, fit_run), joint)))
        out = {}
        for label, env in (("urdf", None), ("mjcf", TORQUE)):
            if env:
                os.environ["ELROBOT_MJCF"] = env
            else:
                os.environ.pop("ELROBOT_MJCF", None)
            pos, _ = replay(os.path.join(RUNS, test_run), joint, par, log)
            out[label] = float(np.sqrt(np.mean((pos - log["position"]) ** 2)))
        os.environ.pop("ELROBOT_MJCF", None)
        check(abs(out["mjcf"] - out["urdf"]) < 0.3, "M%d held-out replay (%s with params from %s): MJCF %.2f vs URDF %.2f ticks RMS" % (
            joint, test_run, fit_run, out["mjcf"], out["urdf"]))


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
    print("all checks passed" if not _fail else "%d check(s) failed" % len(_fail))
    sys.exit(1 if _fail else 0)
