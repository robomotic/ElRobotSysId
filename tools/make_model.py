#!/usr/bin/env python3
"""Write the identified ElRobot follower model (MJCF and URDF) from the norma-core URDF, servo_params.toml and
sysid_safety.toml, so the identified parameters travel with a model file instead of being applied at runtime only.

    python3 tools/make_model.py [--out model]          (needs mujoco and numpy)

Writes, into --out:
- elrobot_follower_identified_torque.xml   MJCF with one torque motor per joint (gear 1, ctrl = N m), named like its
  joint: for a servo step loop (tools/servo_sim.py, unity/ElRobotServoDriver.cs) that computes the ST3215's torque
  every 1 ms step. Use this one for sim2real.
- elrobot_follower_identified_voltage.xml  MJCF with the motor electrics as affine actuators (ctrl = motor voltage,
  tau = Kt*eta*N/R * V - Kt*eta*N*Ke*N/R * qdot): MuJoCo alone, no step loop. Lacks the delay, dead zone, firmware loop,
  protection and heating. Not both in one file: the back-EMF term acts even at ctrl 0 and would add to the step loop's.
- elrobot_follower_identified.urdf          the URDF with <dynamics damping friction> and the calibrated limits, for
  tools that read URDF only (no actuator model is possible in URDF).
- assets/                                   the norma-core meshes (Apache-2.0, see README.md there).

Both MJCF files carry: per-joint damping, armature, static friction as a stiff frictionloss (solreffriction 0.002,
solimpfriction 0.99/0.999, option noslip_iterations 10: MuJoCo's default lets a held arm creep), calibrated joint
ranges (+-5 ticks), the gripper jaws coupled to M8 by equality constraints (the URDF's mimic, which MuJoCo's URDF
import drops), joint position/velocity and actuator force sensors, keyframes `level` and `load`, a 1 ms timestep, and
the step-loop-only parameters in <custom> (numeric "M<n>.<servo_params key>", text "source").

Collisions: every robot geom has contype 2 / conaffinity 1, so the robot does NOT collide with itself but does collide
with anything added at MuJoCo's defaults (contype/conaffinity 1: a table, objects, a ball). Self-collision is off on
purpose: MuJoCo collides meshes as convex hulls, and with those the gear and jaws overlap by 9-11 mm and the base and
first link by 28 mm at every pose, and in the folded pose the arm sits in all day the links overlap by up to 9 mm, a
pose the real arm holds without touching.
"""
import argparse
import datetime
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params_file  # noqa: E402
from elrobot_model import JOINTS, RAD_PER_TICK, URDF, ticks_to_q  # noqa: E402
from servo_sim import FILE_KEYS, ServoParams  # noqa: E402

RANGE_TOL_TICKS = 5.0  # as the app (src/safety.rs RANGE_TOL_TICKS)
SOLREF_FRICTION = "0.002 1"
SOLIMP_FRICTION = "0.99 0.999 0.001 0.5 2"
GRIPPER = "rev_motor_08"
LEVEL = [2003, 1002, 1942, 3185, 1864, 1892, 2226]
LOAD = [2001, 1750, 2100, 2450, 1881, 1869, 2244]
MOTORS = JOINTS + [GRIPPER]


def indent(el, level=0):
    """Pretty-print in place (ElementTree.indent needs Python 3.9)."""
    pad = "\n" + "  " * level
    if len(el):
        if not (el.text or "").strip():
            el.text = pad + "  "
        for child in el:
            indent(child, level + 1)
        if not (child.tail or "").strip():
            child.tail = pad
    if level and not (el.tail or "").strip():
        el.tail = pad


def fmt(x):
    return ("%.6g" % x) if abs(x) >= 1e-4 or x == 0 else ("%.4e" % x)


def compile_urdf_to_mjcf(urdf, workdir):
    """The URDF as MJCF text (fixed links fused), via MuJoCo's importer."""
    assets = os.path.join(os.path.dirname(urdf), "assets")
    u = open(urdf).read().replace('filename="assets/', 'filename="')
    u = u.replace(
        '<robot name="Elrobot" >',
        '<robot name="Elrobot"><mujoco><compiler meshdir="%s" balanceinertia="true" boundmass="0.001" '
        'boundinertia="1e-8" fusestatic="true"/></mujoco>' % assets, 1)
    path = os.path.join(workdir, "in.urdf")
    open(path, "w").write(u)
    mujoco.MjModel.from_xml_path(path)
    out = os.path.join(workdir, "raw.xml")
    mujoco.mj_saveLastXML(out, mujoco.MjModel.from_xml_path(path))
    return open(out).read(), assets


def mimics(urdf):
    """{follower joint: (master, multiplier, offset)} from the URDF's <mimic> tags."""
    out = {}
    for j in ET.parse(urdf).getroot().iter("joint"):
        m = j.find("mimic")
        if m is not None:
            out[j.get("name")] = (m.get("joint"), float(m.get("multiplier", "1")), float(m.get("offset", "0")))
    return out


def joint_range_rad(cal, j):
    """Calibrated range of joint index j (0..6) in rad, with the app's tolerance; None for missing calibration."""
    zero, sign = cal["zero"][j], cal["sign"][j]
    lo_t, hi_t = cal["range_min"][j] - RANGE_TOL_TICKS, cal["range_max"][j] + RANGE_TOL_TICKS
    a, b = sign * (lo_t - zero) * RAD_PER_TICK, sign * (hi_t - zero) * RAD_PER_TICK
    return min(a, b), max(a, b)


def stall_torque(p):
    """Torque at the duty cap, stalled, at 25 C (N m): the actuator force limit."""
    return p.kt_eta_n * p.duty_cap * p.v_bus / p.r_ohm


def build_mjcf(raw, params, cal, mim, variant, keyframes):
    root = ET.fromstring(raw)
    root.set("model", "elrobot_follower_identified_%s" % variant)
    comp = root.find("compiler")
    comp.set("meshdir", "assets")
    comp.set("angle", "radian")
    opt = root.find("option")
    if opt is None:
        opt = ET.Element("option")
        root.insert(list(root).index(comp) + 1, opt)
    opt.set("timestep", "0.001")
    opt.set("noslip_iterations", "10")
    joints = {j.get("name"): j for j in root.iter("joint")}
    for k, name in enumerate(MOTORS):
        p = params[name]
        el = joints[name]
        el.set("damping", fmt(p.damping))
        el.set("armature", fmt(p.armature))
        el.set("frictionloss", fmt(p.static_friction))
        el.set("solreffriction", SOLREF_FRICTION)
        el.set("solimpfriction", SOLIMP_FRICTION)
        if k < 7:
            lo, hi = joint_range_rad(cal, k)
            el.set("range", "%s %s" % (fmt(lo), fmt(hi)))
            el.set("limited", "true")
        # The importer copies the URDF's datasheet effort (2.94 N m) here: use the identified stall torque at the cap.
        t = stall_torque(p)
        el.set("actuatorfrcrange", "%s %s" % (fmt(-t), fmt(t)))
    for g in root.iter("geom"):
        g.set("contype", "2")
        g.set("conaffinity", "1")
    # Gripper jaws follow M8 (URDF mimic): q_follower = offset + multiplier * q_master.
    for tag in ("equality", "contact", "actuator", "sensor", "keyframe", "custom"):
        old = root.find(tag)
        if old is not None:
            root.remove(old)
    if mim:
        eq = ET.SubElement(root, "equality")
        for follower, (master, mult, off) in sorted(mim.items()):
            ET.SubElement(eq, "joint", name="mimic_" + follower, joint1=follower, joint2=master,
                          polycoef="%s %s 0 0 0" % (fmt(off), fmt(mult)))
    act = ET.SubElement(root, "actuator")
    for name in MOTORS:
        p = params[name]
        if variant == "torque":
            t = stall_torque(p)
            ET.SubElement(act, "motor", name=name, joint=name, gear="1", ctrllimited="true",
                          ctrlrange="%s %s" % (fmt(-t), fmt(t)))
        else:
            gain = p.kt_eta_n / p.r_ohm
            v = p.duty_cap * p.v_bus
            ET.SubElement(act, "general", name=name, joint=name, ctrllimited="true", ctrlrange="%s %s" % (fmt(-v), fmt(v)),
                          gaintype="fixed", gainprm=fmt(gain), biastype="affine",
                          biasprm="0 0 %s" % fmt(-gain * p.ke_n))
    sen = ET.SubElement(root, "sensor")
    for name in MOTORS:
        ET.SubElement(sen, "jointpos", name="pos_" + name, joint=name)
        ET.SubElement(sen, "jointvel", name="vel_" + name, joint=name)
        ET.SubElement(sen, "actuatorfrc", name="frc_" + name, actuator=name)
    key = ET.SubElement(root, "keyframe")
    for kname, qpos in keyframes:
        ET.SubElement(key, "key", name=kname, qpos=" ".join(fmt(x) for x in qpos))
    cus = ET.SubElement(root, "custom")
    for k, name in enumerate(MOTORS):
        p = params[name]
        for fkey, attr in FILE_KEYS.items():
            ET.SubElement(cus, "numeric", name="M%d.%s" % (k + 1, fkey), data=fmt(getattr(p, attr)))
        if k < 7:
            ET.SubElement(cus, "numeric", name="M%d.zero_ticks" % (k + 1), data=fmt(cal["zero"][k]))
            ET.SubElement(cus, "numeric", name="M%d.sign" % (k + 1), data=fmt(cal["sign"][k]))
    ET.SubElement(cus, "text", name="source", data=provenance())
    sc = servo_config()
    if sc:
        cfg, runs = sc
        for k in CONFIG_KEYS + ["test_acc"]:
            ET.SubElement(cus, "numeric", name="config.%s" % k, data=str(cfg[k]))
        ET.SubElement(cus, "text", name="servo_config", data="Valid for ST3215 servos configured as during the sysid runs "
                      "(%s): %s. Other settings (e.g. LeRobot's P 32 / D 32) change the behaviour: re-identify."
                      % (", ".join(runs), config_summary(cfg)))
    indent(root)
    head = ("<!-- Identified ElRobot follower (%s actuators), generated by ElRobotSysId tools/make_model.py; do not edit by\n"
            "     hand: change servo_params.toml / sysid_safety.toml and regenerate. Geometry and meshes: norma-core\n"
            "     elrobot_follower.urdf (Apache-2.0). See model/README.md.\n"
            "     Servo configuration these parameters are valid for: %s -->\n" % (
                variant, comment_safe(config_summary(servo_config()[0])) if servo_config() else "unknown"))
    return head + ET.tostring(root, encoding="unicode") + "\n"


# Servo registers the identified parameters depend on (meta.toml keys of every run; see model/README.md).
CONFIG_KEYS = ["p_coef", "d_coef", "i_coef", "max_torque", "torque_limit", "goal_speed", "cw_dead_zone", "ccw_dead_zone",
               "min_startup_force", "mode", "protection_current", "protection_time", "overload_torque", "protective_torque",
               "overcurrent_protection_time", "max_temperature_c", "max_voltage_dv", "min_voltage_dv", "torque_enable"]
RUNS = os.path.join(params_file.REPO, "data", "sysid_runs")


def servo_config(runs_dir=RUNS):
    """The servo configuration of the sysid runs: {key: int}, the per-test Acc, and the runs. All 8 servos in all runs
    must agree on CONFIG_KEYS (the resting Acc differs per joint; the tool sets the tested joint's Acc for its test)."""
    import glob
    found, accs, runs = {}, set(), []
    for meta in sorted(glob.glob(os.path.join(runs_dir, "*", "meta.toml"))):
        text = open(meta).read()
        runs.append(os.path.basename(os.path.dirname(meta)))
        accs.add(int(re.search(r"^acc = (\d+)", text, re.M).group(1)))  # the run's --acc (first acc line: top level)
        for blk in re.findall(r"\[servo\.M\d\](.*?)(?=\n\[|\Z)", text, re.S):
            for k in CONFIG_KEYS:
                m = re.search(r"^%s = (0x[0-9a-f]+|\d+)" % k, blk, re.M)
                if m:
                    found.setdefault(k, set()).add(int(m.group(1), 0))
    if not runs:
        return None
    mixed = {k: sorted(v) for k, v in found.items() if len(v) != 1}
    if mixed or len(accs) != 1:
        sys.exit("servo configuration differs between servos or runs: %s, test Acc %s. Identify each configuration "
                 "separately." % (mixed, sorted(accs)))
    cfg = {k: next(iter(v)) for k, v in found.items()}
    cfg["test_acc"] = next(iter(accs))
    return cfg, runs


def config_summary(cfg):
    return ("P %(p_coef)d, D %(d_coef)d, I %(i_coef)d; Max Torque %(max_torque)d and Torque Limit %(torque_limit)d "
            "(duty cap %(cap)g %%); Acc %(test_acc)d (servo maximum) during each joint's test; Goal Speed %(goal_speed)d; "
            "CW/CCW dead zone %(cw_dead_zone)d/%(ccw_dead_zone)d; min startup force %(min_startup_force)d; mode %(mode)d "
            "(position); protection current %(protection_current)d x 6.5 mA, overload %(overload_torque)d %% for "
            "%(protection_time)d x 10 ms -> %(protective_torque)d %%; max %(max_temperature_c)d C" % dict(cfg, cap=cfg["max_torque"] / 10))


def comment_safe(text):
    """XML comments may not contain "--" (e.g. "--fit" in the provenance)."""
    while "--" in text:
        text = text.replace("--", "- -")
    return text.rstrip("-")


def provenance():
    try:
        sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=params_file.REPO, capture_output=True,
                             text=True).stdout.strip()
    except OSError:
        sha = "?"
    pf = params_file.load(params_file.PARAMS)[""]
    return "ElRobotSysId %s; servo_params.toml fitted %s (%s); arm %s; generated %s" % (
        sha, pf.get("fitted", "?"), pf.get("source", "?"), pf.get("arm", "?"), datetime.date.today().isoformat())


def keyframe_qpos(m, ticks7):
    q = np.zeros(m.nq)
    for k, name in enumerate(JOINTS):
        q[m.joint(name).qposadr[0]] = ticks_to_q(ticks7)[k]
    return q


def build_urdf(urdf, params, cal, out_path):
    tree = ET.parse(urdf)
    root = tree.getroot()
    for j in root.iter("joint"):
        name = j.get("name")
        if name not in MOTORS:
            continue
        p = params[name]
        k = MOTORS.index(name)
        dyn = j.find("dynamics")
        if dyn is None:
            dyn = ET.SubElement(j, "dynamics")
        dyn.set("damping", fmt(p.damping))
        dyn.set("friction", fmt(p.static_friction))
        lim = j.find("limit")
        if lim is None:
            lim = ET.SubElement(j, "limit")
        if k < 7:
            lo, hi = joint_range_rad(cal, k)
            lim.set("lower", fmt(lo))
            lim.set("upper", fmt(hi))
        lim.set("effort", fmt(stall_torque(p)))
        lim.set("velocity", fmt(p.duty_cap * p.v_bus / p.ke_n))  # no-load speed at the duty cap
    # MuJoCo's URDF importer drops mesh folders and looks next to the file: this MuJoCo-only block (other URDF parsers
    # ignore it) points it at assets/, so the same file loads in MuJoCo and in ROS-style tools.
    for old in root.findall("mujoco"):
        root.remove(old)
    mj = ET.Element("mujoco")
    # balanceinertia/boundmass: norma-core's Gripper_Gear has a near-zero mass/inertia MuJoCo refuses otherwise.
    ET.SubElement(mj, "compiler", meshdir="assets", discardvisual="false", balanceinertia="true", boundmass="0.001",
                  boundinertia="1e-8")
    root.insert(0, mj)
    indent(root)
    body = ET.tostring(root, encoding="unicode")
    head = ('<?xml version="1.0"?>\n<!-- Identified ElRobot follower, generated by ElRobotSysId tools/make_model.py from the\n'
            '     norma-core elrobot_follower.urdf (Apache-2.0): <dynamics> = gearbox damping and static friction, <limit> =\n'
            '     calibrated range (+-5 ticks), stall torque at the duty cap and no-load speed. %s\n'
            '     Servo configuration these values are valid for: %s -->\n'
            % (comment_safe(provenance()), comment_safe(config_summary(servo_config()[0]) if servo_config() else "unknown")))
    open(out_path, "w").write(head + body + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(params_file.REPO, "model"))
    ap.add_argument("--urdf", default=URDF)
    a = ap.parse_args()
    params = {name: ServoParams.from_file(k + 1) for k, name in enumerate(MOTORS)}
    cal = params_file.calibration()
    if not all(cal.get(k) for k in ("zero", "sign", "range_min", "range_max")):
        sys.exit("sysid_safety.toml lacks zero/sign/range_min/range_max")
    mim = mimics(a.urdf)
    os.makedirs(os.path.join(a.out, "assets"), exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        raw, assets = compile_urdf_to_mjcf(a.urdf, td)
        # Meshes referenced by the model, copied next to it.
        for f in sorted(set(re.findall(r'file="([^"]+)"', raw))):
            shutil.copy2(os.path.join(assets, os.path.basename(f)), os.path.join(a.out, "assets", os.path.basename(f)))
        lic = os.path.join(os.path.dirname(os.path.dirname(a.urdf)), "LICENSE")
        if os.path.exists(lic):
            shutil.copy2(lic, os.path.join(a.out, "assets", "LICENSE-norma-core"))
        # Keyframes need the compiled joint layout.
        probe = os.path.join(td, "probe.xml")
        open(probe, "w").write(build_mjcf(raw, params, cal, mim, "torque", []).replace(
            'meshdir="assets"', 'meshdir="%s"' % os.path.join(os.path.abspath(a.out), "assets")))
        m = mujoco.MjModel.from_xml_path(probe)
        keys = [("level", keyframe_qpos(m, LEVEL)), ("load", keyframe_qpos(m, LOAD))]
        for variant in ("torque", "voltage"):
            xml = build_mjcf(raw, params, cal, mim, variant, keys)
            path = os.path.join(a.out, "elrobot_follower_identified_%s.xml" % variant)
            open(path, "w").write(xml)
            mm = mujoco.MjModel.from_xml_path(path)  # must load
            print("written %s: nq %d, nu %d, %d bodies, %d meshes, %d equalities" % (
                os.path.relpath(path), mm.nq, mm.nu, mm.nbody, mm.nmesh, mm.neq))
    urdf_out = os.path.join(a.out, "elrobot_follower_identified.urdf")
    build_urdf(a.urdf, params, cal, urdf_out)
    mujoco.MjModel.from_xml_path(urdf_out)  # must load (meshes in assets/)
    print("written %s" % os.path.relpath(urdf_out))


if __name__ == "__main__":
    main()
