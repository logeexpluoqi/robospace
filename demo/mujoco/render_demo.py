#!/usr/bin/env python3
"""
render_demo.py - render the robospace modified DH models / IK trajectories inside MuJoCo.

The script is the Python half of the MuJoCo demo:

  1. it reads the JSON written by the C++ program `mj_export` (build/mj_export.json) which
     contains, for every robot, the modified DH table (`links`), a joint trajectory obtained
     from `ik()` (`trajectory`) and the matching `fk()` poses (`fk_pose`);
  2. it turns the modified DH table into an MJCF scene - no robot is modelled twice, the MJCF
     is generated from the library's own parameters. The modified DH link transform
         T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
     is mapped to MuJoCo as
         body i placement (relative to the previous joint) = Rx(alpha_i) * Dx(a_i)
         + a hinge (revolute) / slide (prismatic) joint about the local z axis,
         + the trailing Dz(d_i) as the placement of the NEXT body
     so that the MuJoCo end frame equals robospace's T(0, n) exactly;
  3. it cross-validates MuJoCo forward kinematics against the library's `fk_pose` for every
     sample and reports the maximum position / orientation error;
  4. it renders the trajectory offscreen to <out-dir>/<robot>.gif (+ poster png), or plays it
     in an interactive window with --gui.

Only `mujoco` + `numpy` + `pillow` are required. Offscreen rendering needs a working GL
backend: on the CI/sandbox machine only `MUJOCO_GL=glfw` works, so that is the default here
and can still be overridden from the environment.
"""

import os

# must be set before `import mujoco`: this environment only renders offscreen through glfw
os.environ.setdefault("MUJOCO_GL", "glfw")

import argparse
import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

# `mujoco` is imported lazily (see load_mujoco) so that --list works without a GL context
mujoco = None


def load_mujoco():
    """Import mujoco (and mujoco.viewer) on demand, with Chinese guidance on failure."""
    global mujoco
    if mujoco is not None:
        return mujoco
    try:
        import mujoco as _mujoco
        import mujoco.viewer  # noqa: F401  (imported for its side effect / API check)
    except Exception as exc:  # pragma: no cover - dependency guidance
        sys.stderr.write(
            "错误: 无法导入 mujoco（%s）。\n"
            "  请安装: pip install mujoco pillow numpy\n"
            "  或在虚拟环境中安装后用环境变量 MUJOCO_PYTHON 指定解释器，例如:\n"
            "    MUJOCO_PYTHON=/path/to/venv/bin/python bash demo/run_mujoco.sh\n" % exc
        )
        sys.exit(2)
    mujoco = _mujoco
    return mujoco

try:
    from PIL import Image
except Exception as exc:  # pragma: no cover - dependency guidance
    sys.stderr.write("错误: 无法导入 pillow（%s）。请执行 pip install pillow\n" % exc)
    sys.exit(2)


# --------------------------------------------------------------------------- math helpers


def rotmat_rx(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotmat_ry(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rotmat_rz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotmat_zyx(eul_deg):
    """R = Rz(rz) * Ry(ry) * Rx(rx), the library's "ZYX" pose convention."""
    rx, ry, rz = (math.radians(v) for v in eul_deg)
    return rotmat_rz(rz) @ rotmat_ry(ry) @ rotmat_rx(rx)


def quat_wxyz(R):
    """Rotation matrix -> unit quaternion in MuJoCo's (w, x, y, z) order."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def fmt_vec(v):
    return " ".join("%.10g" % x for x in v)


# --------------------------------------------------------------------------- MJCF builder


class Body:
    """Minimal body node used to serialise the generated MJCF tree."""

    def __init__(self, name, pos, quat):
        self.name = name
        self.pos = np.asarray(pos, dtype=float)
        self.quat = None if quat is None else np.asarray(quat, dtype=float)
        self.joints = []  # list of attribute dicts
        self.geoms = []  # list of attribute dicts
        self.children = []

    def to_xml(self, indent=4):
        pad = " " * indent
        if self.quat is None:
            head = f'{pad}<body name="{self.name}">'
        else:
            head = (f'{pad}<body name="{self.name}" pos="{fmt_vec(self.pos)}" '
                    f'quat="{fmt_vec(self.quat)}">')
        lines = [head]
        for j in self.joints:
            note = j.get("_comment")
            if note:
                lines.append(f"{pad}  <!-- {note} -->")
            attrs = " ".join(f'{k}="{v}"' for k, v in j.items() if k != "_comment")
            lines.append(f"{pad}  <joint {attrs}/>")
        for g in self.geoms:
            attrs = " ".join(f'{k}="{v}"' for k, v in g.items())
            lines.append(f"{pad}  <geom {attrs}/>")
        for c in self.children:
            lines.append(c.to_xml(indent + 2))
        lines.append(f"{pad}</body>")
        return "\n".join(lines)


def is_locked(link):
    """A joint whose limits collapse (qlim = {c, c}) rigidly locks its link.

    MuJoCo rejects `range` with range[0] == range[1] ("range[0] should be smaller than
    range[1]"), so such a joint is emitted with a +-1e-9 band plus limited="true": it is a
    legal, equivalent way to express a locked joint, and the renderer always drives it to its
    one constant value, so it never moves during the animation.
    """
    lo, hi = link["qlim"]
    return abs(hi - lo) <= 1e-12


def link_placement(links, i):
    """Fixed placement Q_i of link body i relative to the previous joint frame.

    T(i-1, i) = Rx(alpha)*Dx(a)*Rz(theta)*Dz(d).  Writing F_i = Rx(alpha_i)*Dx(a_i) and
    keeping the constant Rz(theta_i) of a prismatic joint inside F_i, the chain is

        frame(i) = frame(i-1) * F_i * [joint motion] * Dz(d_i)          (revolute)
        frame(i) = frame(i-1) * F_i * [joint motion]                   (prismatic)

    so body i is placed by Q_i = Dz(d_(i-1)) * F_i: the previous link's trailing d offset is
    carried by the next body's placement (its rotation is Rx(alpha_i), i.e. the x axis of Q_i
    is unchanged by the Dz translation, hence the simple translation vector below).
    """
    lk = links[i]
    alpha = math.radians(lk["alpha"])
    if lk["type"] == "revolute":
        rot = rotmat_rx(alpha)
    else:
        rot = rotmat_rx(alpha) @ rotmat_rz(math.radians(lk["theta"]))
    prev_d = links[i - 1]["d"] if (i > 0 and links[i - 1]["type"] == "revolute") else 0.0
    pos = np.array([lk["a"], 0.0, prev_d])
    return pos, rot


def end_body_offset(links):
    """Placement of the end frame relative to the last link body (its trailing Dz(d))."""
    last = links[-1]
    if last["type"] == "revolute":
        return np.array([0.0, 0.0, last["d"]])
    return np.zeros(3)


def build_tree(robot):
    """Generate the MJCF body tree (base -> L1 -> ... -> Ln -> ee) from the MDH table."""
    links = robot["links"]
    n = len(links)
    dims = [abs(l["a"]) for l in links] + [abs(l["d"]) for l in links]
    size = max(dims) if max(dims) > 0 else 0.0
    radius = 0.05 * size if size > 0 else 20.0
    radius = max(radius, 8.0)

    base = Body("base", np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))
    bodies = [base]
    parent = base
    for i in range(n):
        pos, rot = link_placement(links, i)
        body = Body(f"L{i + 1}", pos, quat_wxyz(rot))
        bodies.append(body)

        lk = links[i]
        if lk["type"] == "revolute":
            lo, hi = math.radians(lk["qlim"][0]), math.radians(lk["qlim"][1])
            jtype, unit = "hinge", "rad"
        else:
            lo, hi = lk["qlim"][0], lk["qlim"][1]
            jtype, unit = "slide", "mm"
        joint = {
            "name": f"j{i + 1}",
            "type": jtype,
            "axis": "0 0 1",
            "range": f"{lo:.12g} {hi:.12g}",
            "limited": "true",
        }
        if is_locked(lk):
            eps = 1e-9
            joint["range"] = f"{lo - eps:.12g} {hi + eps:.12g}"
            joint["_comment"] = (
                f"locked link: qlim={{{lk['qlim'][0]:g}, {lk['qlim'][1]:g}}} ({unit}) -> MuJoCo needs "
                f"range[0] < range[1], so a +-{eps:g} band expresses the lock; the joint is always "
                f"driven to its one constant value and never moves"
            )
        body.joints.append(joint)
        if lk["type"] == "prismatic":
            # a prismatic joint needs a visible rail: draw it in the PARENT frame so it does
            # not move with the slider. In the parent frame the joint axis is Q_i.rot * z and
            # the joint origin is Q_i.pos.
            axis = rot @ np.array([0.0, 0.0, 1.0])
            lo_pt = pos + axis * lo
            hi_pt = pos + axis * hi
            if np.linalg.norm(hi_pt - lo_pt) > 1e-9:
                parent.geoms.append({
                    "name": f"rail{i + 1}",
                    "type": "cylinder",
                    "fromto": f"{fmt_vec(lo_pt)} {fmt_vec(hi_pt)}",
                    "size": "%.6g" % (radius * 0.35),
                    "material": "rail",
                    "contype": "0",
                    "conaffinity": "0",
                })

        # the limb that connects this joint to the next one (or to the tool)
        if i + 1 < n:
            child_pos = link_placement(links, i + 1)[0]
        else:
            child_pos = end_body_offset(links)
        length = float(np.linalg.norm(child_pos))
        if length > 1e-6:
            body.geoms.append({
                "name": f"limb{i + 1}",
                "type": "capsule",
                "fromto": f"{fmt_vec(np.zeros(3))} {fmt_vec(child_pos)}",
                "size": "%.6g" % radius,
                "material": "link",
                "contype": "0",
                "conaffinity": "0",
            })
        else:
            body.geoms.append({
                "name": f"hub{i + 1}",
                "type": "sphere",
                "pos": "0 0 0",
                "size": "%.6g" % (radius * 1.15),
                "material": "link",
                "contype": "0",
                "conaffinity": "0",
            })
        if lk["type"] == "prismatic":
            body.geoms.append({
                "name": f"carriage{i + 1}",
                "type": "box",
                "pos": "0 0 0",
                "size": "%.6g %.6g %.6g" % (radius * 1.6, radius * 1.6, radius * 1.6),
                "material": "carriage",
                "contype": "0",
                "conaffinity": "0",
            })

        parent.children.append(body)
        parent = body

    # end frame: robospace's T(0, n); a site there is what the cross-validation compares
    ee = Body("ee", end_body_offset(links), np.array([1.0, 0.0, 0.0, 0.0]))
    ee.joints = []
    ee.geoms.append({
        "name": "tool",
        "type": "box",
        "pos": f"0 0 {radius * 2.0:.6g}",
        "size": "%.6g %.6g %.6g" % (radius, radius, radius * 2.0),
        "material": "tool",
        "contype": "0",
        "conaffinity": "0",
    })
    parent.children.append(ee)
    return base, bodies, ee, radius


def build_model_xml(robot, floor_z):
    base, bodies, ee, radius = build_tree(robot)
    name = robot["name"]

    # optional floor + pedestal: floor_z is None during the first (measuring) pass
    if floor_z is not None:
        height = max(0.0, -floor_z)
        if height > 1.0:
            base.geoms.append({
                "name": "pedestal",
                "type": "cylinder",
                "fromto": f"0 0 {floor_z:.6g} 0 0 0",
                "size": "%.6g" % (radius * 3.0),
                "material": "base",
                "contype": "0",
                "conaffinity": "0",
            })
    base.geoms.append({
        "name": "base_plate",
        "type": "cylinder",
        "fromto": "0 0 0 0 0 %.6g" % (radius * 2.0),
        "size": "%.6g" % (radius * 2.4),
        "material": "base",
        "contype": "0",
        "conaffinity": "0",
    })

    span = 3000.0
    xml = [f'<mujoco model="robospace_{name}">']
    xml.append('  <compiler angle="radian" autolimits="true"/>')
    xml.append('  <option gravity="0 0 -9.81" integrator="implicitfast"/>')
    xml.append('  <visual>')
    xml.append('    <headlight diffuse="0.7 0.7 0.7" ambient="0.35 0.35 0.35" specular="0 0 0"/>')
    xml.append('    <rgba haze="0.15 0.25 0.35 1"/>')
    xml.append('    <global azimuth="140" elevation="-22" fovy="45"/>')
    xml.append('  </visual>')
    xml.append('  <asset>')
    xml.append('    <texture type="skybox" builtin="gradient" rgb1="0.35 0.55 0.75" '
               'rgb2="0.05 0.07 0.12" width="512" height="3072"/>')
    xml.append('    <texture type="2d" name="groundplane" builtin="checker" mark="edge" '
               'rgb1="0.22 0.26 0.30" rgb2="0.14 0.17 0.20" markrgb="0.75 0.75 0.75" '
               'width="300" height="300"/>')
    xml.append('    <material name="groundplane" texture="groundplane" texuniform="true" '
               'texrepeat="3 3" reflectance="0.15"/>')
    xml.append('    <material name="link" rgba="0.90 0.42 0.16 1"/>')
    xml.append('    <material name="base" rgba="0.35 0.37 0.42 1"/>')
    xml.append('    <material name="rail" rgba="0.55 0.58 0.62 1"/>')
    xml.append('    <material name="carriage" rgba="0.85 0.80 0.25 1"/>')
    xml.append('    <material name="tool" rgba="0.20 0.65 0.90 1"/>')
    xml.append('  </asset>')
    xml.append('  <worldbody>')
    xml.append('    <light pos="300 -500 900" dir="-0.3 0.5 -0.8" directional="true" '
               'diffuse="0.9 0.9 0.9"/>')
    if floor_z is not None:
        xml.append(f'    <geom name="floor" type="plane" size="{span:.0f} {span:.0f} 1" '
                   f'pos="0 0 {floor_z:.6g}" material="groundplane" contype="0" conaffinity="0"/>')
    xml.append(base.to_xml(indent=4))
    xml.append('  </worldbody>')
    xml.append('</mujoco>')
    text = "\n".join(xml)
    # the end frame of robospace's T(0, n) is the "ee" body; expose it as a site so the
    # cross-validation can read its world pose
    tag = '<body name="ee"'
    idx = text.find(tag)
    if idx >= 0:
        end = text.find(">", idx) + 1
        text = text[:end] + '\n      <site name="ee" pos="0 0 0" size="1"/>' + text[end:]
    return text


# --------------------------------------------------------------------------- joint helpers


def joint_const(link):
    """Constant added to the joint variable: theta_const + offset (rev) / d + offset (prism)."""
    if link["type"] == "revolute":
        return math.radians(link["theta"] + link["offset"])
    return link["d"] + link["offset"]


def qpos_value(links, i, q):
    lk = links[i]
    if lk["type"] == "revolute":
        return math.radians(q[i]) + joint_const(lk)
    return q[i] + joint_const(lk)


# --------------------------------------------------------------------------- cross check


def rot_angle_deg(Ra, Rb):
    """Angle of Ra^T * Rb in degrees, via the Frobenius metric.

    ||Ra - Rb||_F = 2*sqrt(2)*sin(theta/2), so theta = 2*asin(||Ra - Rb||_F / (2*sqrt(2))).
    This stays accurate for near-identical rotations, where acos((tr-1)/2) already has a
    precision floor of ~1e-6 deg because the trace is 3 to within ~1e-15.
    """
    s = float(np.linalg.norm(Ra - Rb)) / (2.0 * math.sqrt(2.0))
    s = max(-1.0, min(1.0, s))
    return math.degrees(2.0 * math.asin(s))


def cross_validate(model, data, robot, traj):
    """Compare MuJoCo FK against the library fk_pose for every sample."""
    links = robot["links"]
    n = len(links)
    jids = []
    for i in range(n):
        jids.append(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"j{i + 1}"))
    sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "ee")
    assert sid >= 0, "ee site missing from the generated model"

    max_pos = 0.0
    max_ang = 0.0
    for k in range(traj.shape[0]):
        for i in range(n):
            data.qpos[model.jnt_qposadr[jids[i]]] = qpos_value(links, i, traj[k])
        mujoco.mj_forward(model, data)
        p_mj = np.array(data.site_xpos[sid])
        R_mj = np.array(data.site_xmat[sid]).reshape(3, 3)
        fk = robot["fk_pose"][k]
        p_lib = np.array(fk[:3], dtype=float)
        R_lib = rotmat_zyx(fk[3:])
        max_pos = max(max_pos, float(np.linalg.norm(p_mj - p_lib)))
        max_ang = max(max_ang, rot_angle_deg(R_lib, R_mj))
    return max_pos, max_ang


def locked_joint_report(links, traj):
    """Check every qlim={c,c} joint: is its driven value CONSTANT over the whole trajectory?

    Returns a list of (joint_name, value, spread); spread == 0 means the joint never moves.
    """
    rows = []
    for i, lk in enumerate(links):
        if not is_locked(lk):
            continue
        vals = np.array([qpos_value(links, i, q) for q in traj], dtype=float)
        rows.append((f"j{i + 1}", float(vals[0]), float(vals.max() - vals.min())))
    return rows


# --------------------------------------------------------------------------- rendering


def resample(traj, frames):
    traj = np.asarray(traj, dtype=float)
    s = traj.shape[0]
    if frames <= 1 or s <= 1:
        return traj[:1]
    idx = np.linspace(0.0, s - 1.0, frames)
    return np.stack([np.interp(idx, np.arange(s), traj[:, j]) for j in range(traj.shape[1])], axis=1)


def camera_bounds(model, data, links, traj):
    """Bounding sphere of the swept geometry (geom centre +/- its bounding radius)."""
    lo = np.array([np.inf] * 3)
    hi = np.array([-np.inf] * 3)
    for q in traj:
        set_qpos(model, data, links, q)
        if data.geom_xpos.shape[0] == 0:
            continue
        lo = np.minimum(lo, (data.geom_xpos - model.geom_rbound[:, None]).min(axis=0))
        hi = np.maximum(hi, (data.geom_xpos + model.geom_rbound[:, None]).max(axis=0))
    center = 0.5 * (lo + hi)
    radius = float(np.linalg.norm(hi - center))
    return center, max(radius, 1.0), float(lo[2])


def set_qpos(model, data, links, q):
    for i in range(len(links)):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"j{i + 1}")
        data.qpos[model.jnt_qposadr[jid]] = qpos_value(links, i, q)
    mujoco.mj_forward(model, data)


def make_camera(center, radius):
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = center
    cam.distance = 2.1 * radius
    cam.azimuth = 130.0
    cam.elevation = -22.0
    return cam


def render_frames(model, data, links, traj, cam, width, height):
    renderer = mujoco.Renderer(model, height=height, width=width)
    frames = []
    for q in traj:
        set_qpos(model, data, links, q)
        renderer.update_scene(data, camera=cam)
        frames.append(renderer.render().copy())
    renderer.close()
    return frames


def save_gif(frames, path, fps):
    imgs = [Image.fromarray(f) for f in frames]
    duration = max(20, int(round(1000.0 / max(fps, 1))))
    imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=duration, loop=0,
                 optimize=True, disposal=2)


def save_mp4(frames, path, fps, width, height):
    """Optional mp4 (only when ffmpeg is available); GIF is always written too."""
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", str(fps), "-i", "-",
        "-an", "-vcodec", "libx264", "-pix_fmt", "yuv420p", str(path),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                            stderr=subprocess.PIPE)
    for f in frames:
        proc.stdin.write(np.ascontiguousarray(f, dtype=np.uint8).tobytes())
    proc.stdin.close()
    if proc.wait() != 0:
        raise RuntimeError(proc.stderr.read().decode(errors="replace"))


def save_poster(frames, path):
    """2x2 montage of four evenly spaced frames."""
    picks = [frames[int(round(i * (len(frames) - 1) / 3.0))] for i in range(4)]
    h, w, _ = picks[0].shape
    canvas = np.zeros((2 * h, 2 * w, 3), dtype=np.uint8)
    for k, f in enumerate(picks):
        r, c = divmod(k, 2)
        canvas[r * h:(r + 1) * h, c * w:(c + 1) * w] = f
    Image.fromarray(canvas).save(path)


def play_gui(model, data, links, traj, fps, title):
    """Interactive playback; the caller falls back to offscreen when this raises."""
    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            viewer.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150, title, "")])
        except Exception:
            pass
        period = 1.0 / max(fps, 1)
        for q in traj:
            if not viewer.is_running():
                break
            t0 = time.time()
            set_qpos(model, data, links, q)
            viewer.sync()
            dt = period - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)


# --------------------------------------------------------------------------- main


def parse_args(argv):
    ap = argparse.ArgumentParser(
        description="用 MuJoCo 渲染 robospace 的 MDH 模型与轨迹，并交叉验证正运动学",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "robot id 与 demo 的对照（JSON 的 demos 字段）：\n"
            "  demo_arm6      -> arm6\n"
            "  demo_arm3      -> arm3_3r arm3_rrp arm3_tool\n"
            "  demo_prismatic -> gantry3 gantry6\n"
            "  demo_arm7      -> arm7\n"
            "  demo_stdh      -> puma560 puma560_tool\n"
        ),
    )
    ap.add_argument("--model-json", default="build/mj_export.json", help="mj_export 生成的 JSON")
    ap.add_argument("--out-dir", default="build/mujoco", help="产物目录（默认 build/mujoco）")
    ap.add_argument("--robot", action="append", default=None,
                    help="只渲染指定机器人 id，可重复；默认全部")
    ap.add_argument("--demo", default=None,
                    help="只渲染某个 demo 覆盖的机型，接受 demo_arm3 或 arm3 两种写法")
    ap.add_argument("--list", action="store_true", help="列出所有机型及其所属 demo 后退出")
    ap.add_argument("--frames", type=int, default=None, help="动画帧数（默认约 5s）")
    ap.add_argument("--fps", type=int, default=None, help="动画帧率（默认 20，动画约 4~6s）")
    ap.add_argument("--gui", action="store_true", help="打开交互窗口播放（无显示环境会失败）")
    ap.add_argument("--width", type=int, default=640, help="渲染宽度（默认 640）")
    ap.add_argument("--height", type=int, default=480, help="渲染高度（默认 480）")
    return ap.parse_args(argv)


def list_robots(robots, demos, json_path):
    """Print the robot / demo catalogue on stdout and return 0 (does not need MuJoCo)."""
    print("================ robospace MuJoCo demo：机型 / demo 清单 ================")
    print(f"模型 JSON: {json_path}")
    print(f"机型 " + str(len(robots)) + " 个，demo " + str(len(demos)) + " 个\n")
    print(f"{'robot id':<14}{'demo':<16}{'运动方式':<10}{'任务维数':>8}{'关节数':>8}  路径")
    for r in robots:
        motion = "关节空间" if r.get("motion") == "joint_space" else "笛卡尔IK"
        desc = r.get("path", {}).get("description", "")
        print(f"{r['name']:<14}{r.get('demo', '?'):<16}{motion:<10}"
              f"{r['task_dim']:>8}{r['joint_count']:>8}  {desc}")
    print("\ndemo -> 机型 对照（--demo 同时接受 demo_xxx 与 xxx 两种写法）:")
    for demo in sorted(demos):
        short = demo[5:] if demo.startswith("demo_") else demo
        print(f"  {demo:<16}(--demo {short}): {' '.join(demos[demo])}")
    return 0


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])

    json_path = Path(args.model_json)
    if not json_path.is_file():
        sys.stderr.write(f"错误: 找不到模型 JSON: {json_path}\n"
                         f"  请先运行 ./build/mj_export --out {json_path}\n")
        return 2
    try:
        doc = json.loads(json_path.read_text(encoding="utf-8"))
    except Exception as exc:
        sys.stderr.write(f"错误: 无法解析 {json_path}: {exc}\n")
        return 2

    all_robots = doc.get("robots", [])
    demos = doc.get("demos", {})

    # --list needs only the JSON, so it runs before MuJoCo is imported
    if args.list:
        return list_robots(all_robots, demos, json_path)

    if args.robot and args.demo:
        sys.stderr.write("错误: --robot 与 --demo 不能同时使用（--demo 已代表一组机型）\n")
        return 2

    robots = all_robots
    if args.robot:
        want = set(args.robot)
        robots = [r for r in all_robots if r["name"] in want]
        missing = want - {r["name"] for r in robots}
        if missing:
            sys.stderr.write("错误: JSON 中不存在机器人: %s\n" % ", ".join(sorted(missing)))
            return 2
    if args.demo:
        demo_name = args.demo if args.demo.startswith("demo_") else "demo_" + args.demo
        robots = [r for r in all_robots if r.get("demo") == demo_name]
        if not robots:
            sys.stderr.write(
                f"错误: 没有属于 demo '{demo_name}' 的机型。\n"
                f"  JSON 中的 demo: {', '.join(sorted(demos)) if demos else '（无）'}\n"
                "  提示: --demo 接受 demo_arm3 或 arm3 两种写法\n")
            return 2
    if not robots:
        sys.stderr.write("错误: 没有可渲染的机器人\n")
        return 2

    load_mujoco()

    fps = args.fps if args.fps else 20
    frames = args.frames if args.frames else max(2, int(round(4.8 * fps)))

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    scope = ("全部机型" if not (args.robot or args.demo)
             else (f"demo {args.demo}" if args.demo else "指定机型"))
    print("================ MuJoCo 渲染 robospace 模型/轨迹 ================")
    print(f"模型 JSON   : {json_path}")
    print(f"输出目录    : {out_dir}")
    print(f"渲染范围    : {scope}（{len(robots)} 个机型）")
    print(f"渲染后端    : MUJOCO_GL={os.environ.get('MUJOCO_GL')}")
    print(f"分辨率/帧率 : {args.width}x{args.height} @ {fps}fps，{frames} 帧 ≈ {frames / fps:.1f}s")
    print(f"模式        : {'交互窗口 (--gui)' if args.gui else '离屏渲染'}\n")

    have_ffmpeg = shutil.which("ffmpeg") is not None
    report = []
    failures = []
    worst_pos = 0.0
    worst_ang = 0.0

    for robot in robots:
        name = robot["name"]
        links = robot["links"]
        traj = np.asarray(robot["trajectory"], dtype=float)
        motion = robot.get("motion", "ik")
        motion_cn = "关节空间演示（无 IK 目标）" if motion == "joint_space" else "笛卡尔路径 + IK"
        print(f"[{name}] demo={robot.get('demo', '?')}，{motion_cn}，"
              f"关节数 {len(links)}，任务维数 {robot['task_dim']}，采样点 {traj.shape[0]}")
        print(f"    路径: {robot.get('path', {}).get('description', '')}")

        # ---- pass 1: build the MJCF from the MDH table and measure the swept volume
        try:
            model_probe = mujoco.MjModel.from_xml_string(build_model_xml(robot, floor_z=None))
        except Exception as exc:
            sys.stderr.write(f"错误: 机器人 {name} 的 MJCF 生成/编译失败: {exc}\n")
            failures.append(name)
            continue
        data_probe = mujoco.MjData(model_probe)
        center, radius, min_z = camera_bounds(model_probe, data_probe, links, traj)

        # ---- pass 2: rebuild with a floor placed below everything that moves
        floor_z = min_z - 0.08 * radius - 5.0
        xml = build_model_xml(robot, floor_z=floor_z)
        try:
            model = mujoco.MjModel.from_xml_string(xml)
        except Exception as exc:
            sys.stderr.write(f"错误: 机器人 {name} 的 MJCF 生成/编译失败: {exc}\n")
            failures.append(name)
            continue
        data = mujoco.MjData(model)
        (out_dir / f"{name}.xml").write_text(xml, encoding="utf-8")

        # ---- cross-validation: MuJoCo FK vs the library fk_pose
        pos_err, ang_err = cross_validate(model, data, robot, traj)
        worst_pos = max(worst_pos, pos_err)
        worst_ang = max(worst_ang, ang_err)
        ok = (pos_err < 1e-6) and (ang_err < 1e-6)
        print(f"    交叉验证: 最大位置误差 = {pos_err:.3e} mm，最大姿态误差 = {ang_err:.3e} deg "
              f"-> {'通过' if ok else '未通过'}")

        # ---- locked joints (qlim = {c, c}): MuJoCo must accept them and they must not move
        for jname, value, spread in locked_joint_report(links, traj):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            jlo, jhi = float(model.jnt_range[jid][0]), float(model.jnt_range[jid][1])
            inside = (jlo - 1e-12) <= value <= (jhi + 1e-12)
            holds = (spread == 0.0) and inside
            print(f"    锁死关节 {jname}: qpos 恒为 {value:.6f}（{traj.shape[0]} 帧极差 {spread:.1e}），"
                  f"range=[{jlo:.3g}, {jhi:.3g}] -> {'MJCF 已编译且该关节全程不动' if holds else '异常'}")
            if not holds:
                ok = False

        if not ok:
            failures.append(name)

        # ---- frames
        fr = resample(traj, frames)

        if args.gui:
            try:
                play_gui(model, data, links, fr, fps, f"robospace / {name}")
                print("    交互窗口播放结束")
            except Exception as exc:
                print(f"    交互模式不可用（{exc}），回退到离屏渲染")
            else:
                report.append((name, motion, pos_err, ang_err, None, None, None))
                continue

        cam = make_camera(center, radius)
        try:
            imgs = render_frames(model, data, links, fr, cam, args.width, args.height)
        except Exception as exc:
            sys.stderr.write(
                f"错误: 机器人 {name} 离屏渲染失败（{exc}）。\n"
                "  本机可能不支持所选 GL 后端，请尝试 MUJOCO_GL=glfw（默认）或检查显示/驱动。\n")
            failures.append(name)
            continue

        gif_path = out_dir / f"{name}.gif"
        poster_path = out_dir / f"{name}_poster.png"
        save_gif(imgs, gif_path, fps)
        save_poster(imgs, poster_path)
        mp4_path = None
        if have_ffmpeg:
            try:
                mp4_path = out_dir / f"{name}.mp4"
                save_mp4(imgs, mp4_path, fps, args.width, args.height)
            except Exception as exc:
                print(f"    mp4 写出失败（忽略，GIF 已生成）: {exc}")
                mp4_path = None

        gif_size = gif_path.stat().st_size
        print(f"    GIF   : {gif_path} ({len(imgs)} 帧, {gif_size / 1024:.0f} KB)")
        print(f"    Poster: {poster_path}")
        if mp4_path is not None:
            print(f"    MP4   : {mp4_path}")
        report.append((name, motion, pos_err, ang_err, gif_path, len(imgs), gif_size))

    # ---- summary
    print("\n================ 汇总 ================")
    print(f"{'机器人':<15}{'运动方式':<10}{'位置误差(mm)':>15}{'姿态误差(deg)':>15}   产物")
    for name, motion, pe, ae, path, nfr, size in report:
        art = "—（仅交互播放）" if path is None else f"{path.name} ({nfr} 帧, {size / 1024:.0f} KB)"
        motion_cn = "关节空间" if motion == "joint_space" else "笛卡尔IK"
        print(f"{name:<15}{motion_cn:<10}{pe:>15.3e}{ae:>15.3e}   {art}")
    for name in failures:
        print(f"{name:<15}{'失败':>25}")

    print(f"\n总体结论: {len(report)}/{len(robots)} 个机型渲染成功且交叉验证通过"
          f"（最差位置误差 {worst_pos:.3e} mm，最差姿态误差 {worst_ang:.3e} deg；"
          f"判据 位置 < 1e-6 mm 且 姿态 < 1e-6 deg）")
    if failures:
        sys.stderr.write(f"\n有 {len(failures)} 个机器人未成功: {', '.join(failures)}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
