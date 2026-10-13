#!/usr/bin/env python3
"""
render_demo.py - render the robospace modified DH models / IK trajectories inside MuJoCo.

The script is the Python half of the MuJoCo demo:

  1. it reads the JSON written by the C++ program `mj_export` (build/mj_export.json) which
     contains, for every robot, the modified DH table (`links`), a joint trajectory obtained
     from `ik()` (`trajectory`) and the matching `fk()` poses (`fk_pose`);
  2. it reads the ROBOT DESCRIPTION of that robot from demo/robot/<id>.xml - a MuJoCo MJCF
     file, one file per robot type, committed to the repository. Those files are GENERATED
     from the library's own DH tables (`--write-robots`) and their drift is checked
     (`--check-robots`), so no robot is modelled twice: the MJCF is the library's model in
     MuJoCo's file format. The modified DH link transform
         T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
     is mapped to MuJoCo as
         body i placement (relative to the previous joint) = Rx(alpha_i) * Dx(a_i)
         + a hinge (revolute) / slide (prismatic) joint about the local z axis,
         + the trailing Dz(d_i) as the placement of the NEXT body
     so that the MuJoCo end frame equals robospace's T(0, n) exactly;
  3. it splices that robot description into a render scene (sky, floor, lights, the green INITIAL
     pose box, the red end-of-path box, the white path corners and the pale trace of the TCP the
     library computed), and injects a highlighted tool FRAME ON the `ee` site - a yellow hub with a
     red/green/blue x/y/z triad that turns with the tool, so the TCP is not merely located but
     ORIENTED, and a few sparse copies of it along the trace show how the frame evolves - so the
     description file itself stays a plain, reusable robot model;
  4. it cross-validates MuJoCo forward kinematics against the library's `fk_pose` for every
     sample and reports the maximum position / orientation error;
  5. it renders the trajectory offscreen to <out-dir>/<robot>.gif (+ poster png), or - with
     --gui - plays it in an interactive window where the animation LOOPS until the window is
     closed. demo/run_demo.py enables --gui automatically when a display is available (e.g.
     WSLg under WSL), so the one-click entry point shows a live window instead of only files.

Only `mujoco` + `numpy` + `pillow` are required. Both the offscreen renderer and the
interactive window need a working GL backend: `MUJOCO_GL=glfw` is the default because it is
the only backend that works in the headless CI/sandbox machine AND under WSLg; it can still be
overridden from the environment.
"""

import os

# must be set before `import mujoco`: this environment only renders offscreen through glfw
os.environ.setdefault("MUJOCO_GL", "glfw")

import argparse
import json
import math
import re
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
            "  demo 的 Python 环境由 uv 管理（demo/pyproject.toml），请用入口脚本运行:\n"
            "    uv run demo/run_demo.py\n"
            "  或在当前解释器里安装: %s -m pip install mujoco numpy pillow\n"
            % (exc, sys.executable)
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
        self.sites = []  # list of attribute dicts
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
        for s in self.sites:
            note = s.get("_comment")
            if note:
                lines.append(f"{pad}  <!-- {note}: {s['name']} -->")
            attrs = " ".join(f'{k}="{v}"' for k, v in s.items() if k != "_comment")
            lines.append(f"{pad}  <site {attrs}/>")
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
    radius = link_radius(links)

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

        # the JOINT itself, in its own colour: a housing on the hinge axis - the body's local z
        # through its origin IS the axis the joint turns about. It is drawn LARGER than the limb
        # capsule (1.4x its radius) so it protrudes as a knuckle; at the limb radius it would sit
        # entirely inside the limb and a joint would be indistinguishable from it.
        if lk["type"] == "revolute":
            body.geoms.append({
                "name": f"joint{i + 1}",
                "type": "cylinder",
                "fromto": "0 0 %.6g 0 0 %.6g" % (-radius * 1.1, radius * 1.1),
                "size": "%.6g" % (radius * 1.4),
                "material": "joint",
                "contype": "0",
                "conaffinity": "0",
            })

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
        limb = np.asarray(child_pos, dtype=float)
        vertical = np.array([0.0, 0.0, limb[2]])
        horizontal = limb - vertical
        if np.linalg.norm(limb) <= 1e-6:
            body.geoms.append({
                "name": f"hub{i + 1}",
                "type": "sphere",
                "pos": "0 0 0",
                "size": "%.6g" % (radius * 1.15),
                "material": "link",
                "contype": "0",
                "conaffinity": "0",
            })
        elif np.linalg.norm(vertical) > 1e-6 and np.linalg.norm(horizontal) > 1e-6:
            # the offset has a vertical AND a horizontal part (a SCARA column, for instance):
            # draw it as a column plus an arm instead of one diagonal link
            body.geoms.append({
                "name": f"column{i + 1}",
                "type": "capsule",
                "fromto": f"{fmt_vec(np.zeros(3))} {fmt_vec(vertical)}",
                "size": "%.6g" % radius,
                "material": "link",
                "contype": "0",
                "conaffinity": "0",
            })
            body.geoms.append({
                "name": f"limb{i + 1}",
                "type": "capsule",
                "fromto": f"{fmt_vec(vertical)} {fmt_vec(limb)}",
                "size": "%.6g" % radius,
                "material": "link",
                "contype": "0",
                "conaffinity": "0",
            })
        else:
            body.geoms.append({
                "name": f"limb{i + 1}",
                "type": "capsule",
                "fromto": f"{fmt_vec(np.zeros(3))} {fmt_vec(limb)}",
                "size": "%.6g" % radius,
                "material": "link",
                "contype": "0",
                "conaffinity": "0",
            })
        if lk["type"] == "prismatic":
            # a round slide bearing rather than a box: it is a real machine part of a linear axis and
            # it keeps the picture free of unexplained cubes
            body.geoms.append({
                "name": f"carriage{i + 1}",
                "type": "cylinder",
                "fromto": "0 0 %.6g 0 0 %.6g" % (-radius * 1.5, radius * 1.5),
                "size": "%.6g" % (radius * 1.5),
                "material": "carriage",
                "contype": "0",
                "conaffinity": "0",
            })

        parent.children.append(body)
        parent = body

    # end frame: robospace's T(0, n); the site there is what the cross-validation compares AND the
    # TCP of the robot: the renderer draws its highlighted dot, and a standalone viewer shows it as
    # a site, so the tool frame is declared exactly once, by the model itself.
    ee = Body("ee", end_body_offset(links), np.array([1.0, 0.0, 0.0, 0.0]))
    ee.joints = []
    ee.sites.append({"name": "ee", "pos": "0 0 0", "size": "1", "_comment": "TCP (robospace T(0, n))"})
    parent.children.append(ee)

    # the mounting flange is part of the robot itself (the pedestal/floor belong to the scene)
    base.geoms.append({
        "name": "base_plate",
        "type": "cylinder",
        "fromto": "0 0 0 0 0 %.6g" % (radius * 2.0),
        "size": "%.6g" % (radius * 2.4),
        "material": "base",
        "contype": "0",
        "conaffinity": "0",
    })
    return base


# --------------------------------------------------------------------------- robot description

#: the committed MuJoCo robot descriptions, one file per robot type: demo/robot/<id>.xml
ROBOT_DIR = Path(__file__).resolve().parents[1] / "robot"

#: materials a robot description defines for itself (the scene reuses them, so a link colour
#: is defined exactly once, in the description file). "link" is the moving limb, "joint" the joint
#: housing on the hinge axis: a robot must never be a single flat colour, or a joint would read as
#: just another part of the limb it happens to sit on.
ROBOT_MATERIALS = [
    ("link", "0.90 0.42 0.16 1"),
    ("joint", "0.20 0.35 0.55 1"),
    ("base", "0.35 0.37 0.42 1"),
    ("rail", "0.55 0.58 0.62 1"),
    ("carriage", "0.80 0.82 0.86 1"),
]

#: vertical field of view of the render camera, in degrees. The camera distance needed to fit the
#: whole swept volume is derived from it (see camera_distance): the scene <global> and both the
#: offscreen and the interactive camera use this one value, so they can never disagree.
FOVY_DEG = 45.0

#: default free-camera orientation (azimuth / elevation, degrees) for every robot
CAM_AZIMUTH = 130.0
CAM_ELEVATION = -22.0

#: head room added on top of the exact fit distance, so the robot never touches the image border
CAM_MARGIN = 1.15


def camera_distance(radius):
    """Distance at which a bounding sphere of `radius` fits in the vertical FOV.

    MuJoCo's ``fovy`` is the VERTICAL field of view: a sphere of radius R is fully inside the
    frustum only from ``d = R / sin(fovy / 2)``. For fovy = 45 deg that is ~2.61 R, so the
    previously used ``2.1 * R`` sat INSIDE the limit and cropped the arm - this is what made the
    initial view look zoomed in. ``CAM_MARGIN`` adds a little head room.
    """
    return CAM_MARGIN * radius / math.sin(math.radians(FOVY_DEG) / 2.0)


def link_radius(links):
    """Visual radius of the limb capsules, scaled to the robot's own dimensions."""
    dims = [abs(l["a"]) for l in links] + [abs(l["d"]) for l in links]
    size = max(dims) if dims else 0.0
    return 20.0 if size <= 0.0 else max(0.05 * size, 8.0)


def provenance_header(robot):
    """The header comment of a robot description: provenance, units and how to regenerate it.

    The numbers in the file are the library's own model, so the header points at the published
    robot they were taken from and at the external check that was run on them.
    """
    m = robot.get("model", {}) or {}
    lines = [
        "robospace 机器人描述文件（MuJoCo MJCF）",
        "",
        "robot id    : " + robot["name"],
        "机型        : " + str(m.get("which", "?")),
        "示例程序    : " + str(robot.get("demo", "?")),
        "关节 / 任务 : %d 个关节，%d 维任务" % (robot["joint_count"], robot["task_dim"]),
        "运动        : " + str(robot.get("path", {}).get("description", "")),
        "",
        "运动学约定  : 改进 DH (Craig)   T(i-1,i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)",
        "              长度单位 mm（即 MuJoCo 的模型单位），角度单位为弧度",
        "参数来源    : " + str(m.get("convention", "")) + "；" + str(m.get("source", "")),
        "外部核验    : " + str(m.get("cross_check", "")),
        "",
        "本文件由库的模型（robospace 的 RoboLink / RoboChain）生成，库是唯一真值，请勿手工修改：",
        "    重新生成 : uv run demo/run_demo.py --write-robots",
        "    漂移校验 : uv run demo/run_demo.py --check-robots",
        "    一致性   : 渲染时 MuJoCo 正运动学会与库的 fk() 逐点比对（判据 1e-6）",
        "",
        "几何        : 连杆用 MuJoCo 原生图元（capsule / sphere / cylinder / box）表达，不含网格",
        "              资产，因此单文件只有几 KB、加载与渲染的内存开销可以忽略。",
        "配色        : 连杆 link 橙色、关节 joint 深蓝（关节轴处的圆柱壳体）、底座 base 灰蓝、",
        "              导轨 rail / 滑块 carriage 银灰；渲染时末端工具坐标系另以红/绿/蓝三轴坐标系高亮。",
        "关节        : j1 .. jn；末端工具坐标系 T(0,n) 为 body \"ee\" 上的 site \"ee\"。",
    ]
    return "<!--\n" + "\n".join(("  " + s).rstrip() for s in lines) + "\n-->"


def build_robot_xml(robot):
    """Serialise ONE robot as a standalone MuJoCo robot description (demo/robot/<id>.xml).

    The link transform T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d) becomes

        body i placement relative to its parent = Dz(d of the previous link) * Rx(alpha_i) * Dx(a_i)
        joint i about the body's local z axis (hinge for revolute, slide for prismatic)
        the trailing Dz(d_i) is carried by the placement of the NEXT body (or of the end frame)

    so the MuJoCo tool frame is exactly robospace's T(0, n).
    """
    base = build_tree(robot)
    xml = [provenance_header(robot)]
    xml.append('<mujoco model="robospace_%s">' % robot["name"])
    xml.append('  <compiler angle="radian" autolimits="true"/>')
    xml.append('  <asset>')
    for mname, rgba in ROBOT_MATERIALS:
        xml.append('    <material name="%s" rgba="%s"/>' % (mname, rgba))
    xml.append('  </asset>')
    xml.append('  <worldbody>')
    xml.append(base.to_xml(indent=4))
    xml.append('  </worldbody>')
    xml.append('</mujoco>')
    return "\n".join(xml) + "\n"


def xml_inner(text, tag):
    """Inner text of the single top level ``<tag>`` element of a robot description."""
    m = re.search(r"<%s(?:\s[^>]*)?>" % tag, text)
    end = text.rfind("</%s>" % tag)
    if m is None or end < 0 or end < m.end():
        raise ValueError("机器人描述文件里找不到成对的 <%s> ... </%s> 元素" % (tag, tag))
    return text[m.end():end].strip("\n")


def is_hand_authored(robot_xml):
    """True for a hand-authored description that carries meshes and must not be regenerated.

    Files produced by --write-robots use MuJoCo primitives only and never contain a <mesh> asset or
    a meshdir; anything that does is treated as hand-authored: the renderer uses it verbatim, and
    --write-robots / --check-robots leave it alone, so an external model is never silently
    overwritten by the generated one.
    """
    return ("<mesh " in robot_xml) or ("meshdir=" in robot_xml)


def robot_meshdir(robot_xml, robot_file):
    """Mesh directory of a description, absolutised so mesh paths survive splicing.

    A mesh-based description points at its meshes through <compiler meshdir="...">, relative to the
    description file. The renderer splices that description into a scene STRING compiled with
    from_xml_string, where a relative meshdir would resolve against the current directory instead -
    so the directory is resolved against the description file here and emitted as an absolute path.
    Returns None when the description declares no meshdir.
    """
    m = re.search(r"<compiler\b[^>]*>", robot_xml)
    if not m:
        return None
    md = re.search(r'meshdir="([^"]*)"', m.group(0))
    if not md:
        return None
    p = Path(md.group(1))
    if not p.is_absolute():
        p = (Path(robot_file).parent / p).resolve()
    return str(p)


def build_scene_xml(robot, robot_xml, floor_z, markers=True, scene_radius=0.0, meshdir=None):
    """Splice a robot description into a render scene: sky, floor, light, TCP dot, pose markers.

    ``floor_z`` is None during the first (measuring) pass and ``markers`` is False then, so the
    swept volume is measured on the ROBOT alone - if the markers were part of the measurement the
    marker size (which is derived from the scene radius) would feed back into its own bounds.

    ``scene_radius`` is the radius of the swept volume in mm; every marker is sized as a fraction of
    it, so the TCP dot stays a visible dot whether the robot travels 100 mm or 3 m.
    """
    name = robot["name"]
    links = robot.get("links", [])
    radius = link_radius(links)
    span = 3000.0

    # marker sizes, relative to the SCENE (see the docstring). They are deliberately SMALL: the TCP
    # frame is the reference that rides the trace and the start/end markers just mark two poses, so
    # none of them may dominate the picture. The TCP frame stays readable by its colour and shape even
    # when it is smaller than the limb capsules.
    scene_radius = max(scene_radius, 1.0)
    tcp_radius = max(3.0, 0.015 * scene_radius)
    r_marker = max(5.0, 0.015 * scene_radius)
    r_trace = max(1.2, 0.0045 * scene_radius)
    r_via = max(3.0, 0.010 * scene_radius)

    xml = ['<mujoco model="robospace_scene_%s">' % name]
    compiler = '  <compiler angle="radian" autolimits="true"'
    if meshdir:
        compiler += ' meshdir="%s"' % meshdir
    xml.append(compiler + '/>')
    xml.append('  <option gravity="0 0 -9.81" integrator="implicitfast"/>')
    xml.append('  <visual>')
    xml.append('    <headlight diffuse="0.7 0.7 0.7" ambient="0.35 0.35 0.35" specular="0 0 0"/>')
    xml.append('    <rgba haze="0.15 0.25 0.35 1"/>')
    xml.append('    <global azimuth="140" elevation="-22" fovy="%.0f"/>' % FOVY_DEG)
    xml.append('  </visual>')
    xml.append('  <asset>')
    xml.append('    <texture type="skybox" builtin="gradient" rgb1="0.35 0.55 0.75" '
               'rgb2="0.05 0.07 0.12" width="512" height="3072"/>')
    xml.append('    <texture type="2d" name="groundplane" builtin="checker" mark="edge" '
               'rgb1="0.22 0.26 0.30" rgb2="0.14 0.17 0.20" markrgb="0.75 0.75 0.75" '
               'width="300" height="300"/>')
    xml.append('    <material name="groundplane" texture="groundplane" texuniform="true" '
               'texrepeat="3 3" reflectance="0.15"/>')
    # markers: green = INITIAL pose, red = END of the path, yellow hub = the TCP, white = the corners
    # of the path, pale blue = the trace ribbon; the coloured triad (x red / y green / z blue) is the
    # TOOL FRAME, so every marker is told apart by SHAPE and colour, never by colour alone
    xml.append('    <material name="pose_init" rgba="0.15 0.85 0.30 1"/>')
    xml.append('    <material name="pose_target" rgba="0.95 0.20 0.20 1"/>')
    xml.append('    <material name="tcp" rgba="1.00 0.95 0.15 1"/>')
    xml.append('    <material name="trace" rgba="0.70 0.83 1.00 1"/>')
    xml.append('    <material name="via_dot" rgba="1.00 1.00 1.00 0.90"/>')
    xml.append('    <material name="axis_x" rgba="0.95 0.22 0.22 1"/>')
    xml.append('    <material name="axis_y" rgba="0.30 0.85 0.30 1"/>')
    xml.append('    <material name="axis_z" rgba="0.30 0.50 0.98 1"/>')
    # the link/base/tool colours are defined by the ROBOT description itself
    xml.append(xml_inner(robot_xml, "asset"))
    xml.append('  </asset>')
    xml.append('  <worldbody>')
    xml.append('    <light pos="300 -500 900" dir="-0.3 0.5 -0.8" directional="true" '
               'diffuse="0.9 0.9 0.9" castshadow="false"/>')
    if floor_z is not None:
        if -floor_z > 1.0:
            xml.append('    <geom name="pedestal" type="cylinder" fromto="0 0 %.6g 0 0 0" '
                       'size="%.6g" material="base" contype="0" conaffinity="0"/>'
                       % (floor_z, radius * 3.0))
        xml.append('    <geom name="floor" type="plane" size="%.0f %.0f 1" pos="0 0 %.6g" '
                   'material="groundplane" contype="0" conaffinity="0"/>'
                   % (span, span, floor_z))

    # ---- THE ROBOT, verbatim from demo/robot/<id>.xml
    world = xml_inner(robot_xml, "worldbody")

    # ---- the TCP: a highlighted tool FRAME on the `ee` site -------------------------------------
    # The tool frame itself is the `ee` site of the robot description; the triad is injected here
    # because its size has to follow the SCENE (a 6 m path would shrink a robot-sized frame to a
    # couple of pixels), so the description file stays a plain robot model.
    if markers:
        tcp_tag = '<body name="ee"'
        idx = world.find(tcp_tag)
        if idx < 0:
            raise ValueError("机器人描述文件里找不到末端 %s body，无法标注 TCP" % tcp_tag)
        end = world.find(">", idx) + 1
        # The tool FRAME, not a dot: the `ee` site's own x / y / z axes drawn as a red / green / blue
        # triad, with a yellow hub at the origin. A sphere could not show a ROTATION - it looks the
        # same at every orientation - so the TCP triad is what makes the tool orientation visible.
        arm = max(20.0, 0.065 * scene_radius)   # length of each triad axis
        shaft = max(2.0, 0.42 * tcp_radius)     # its thickness
        triad = [
            '      <geom name="tcp" type="sphere" pos="0 0 0" size="%.6g" material="tcp" '
            'contype="0" conaffinity="0"/>' % tcp_radius,
            '      <geom name="tcp_x" type="capsule" fromto="0 0 0 %.6g 0 0" size="%.6g" '
            'material="axis_x" contype="0" conaffinity="0"/>' % (arm, shaft),
            '      <geom name="tcp_y" type="capsule" fromto="0 0 0 0 %.6g 0" size="%.6g" '
            'material="axis_y" contype="0" conaffinity="0"/>' % (arm, shaft),
            '      <geom name="tcp_z" type="capsule" fromto="0 0 0 0 0 %.6g" size="%.6g" '
            'material="axis_z" contype="0" conaffinity="0"/>' % (arm, shaft),
        ]
        world = world[:end] + "\n" + "\n".join(triad) + world[end:]
    xml.append(world)

    if not markers:
        xml.append('  </worldbody>')
        xml.append('</mujoco>')
        return "\n".join(xml) + "\n"

    # ---- pose markers: WHERE the motion starts (green BOX), WHERE it ends (red BOX), the path (pale
    # dots), the path corners (white dots) and the TCP frame drawn above ----------------------------
    p_init = robot.get("initial_pose")
    p_tgt = robot.get("target_pose")
    if p_init:
        xml.append('    <geom name="pose_init" type="box" material="pose_init" contype="0" '
                   'conaffinity="0" pos="%.6g %.6g %.6g" size="%.6g %.6g %.6g"/>'
                   % (p_init[0], p_init[1], p_init[2], r_marker, r_marker, r_marker))
    if p_tgt:
        xml.append('    <geom name="pose_target" type="box" material="pose_target" contype="0" '
                   'conaffinity="0" pos="%.6g %.6g %.6g" size="%.6g %.6g %.6g"/>'
                   % (p_tgt[0], p_tgt[1], p_tgt[2], r_marker, r_marker, r_marker))

    # the TCP trace the LIBRARY computed (fk_pose): a thin CONTINUOUS ribbon (capsules joining
    # consecutive samples) rather than a cloud of dots - it reads as one smooth curve, and the TCP
    # frame visibly rides along it
    fk = robot.get("fk_pose") or []
    if len(fk) > 2:
        step = max(1, len(fk) // 200)
        pts = list(range(step, len(fk), step))
        if pts[-1] != len(fk) - 1:
            pts.append(len(fk) - 1)  # always land on the exact last sample
        prev = 0
        for m, k in enumerate(pts):
            a, b = fk[prev], fk[k]
            xml.append('    <geom name="trace_%d" type="capsule" fromto="%.6g %.6g %.6g %.6g %.6g %.6g" '
                       'size="%.6g" material="trace" contype="0" conaffinity="0"/>'
                       % (m, a[0], a[1], a[2], b[0], b[1], b[2], r_trace))
            prev = k

        # sparse TOOL-FRAME snapshots along the trace: the same coloured triad as the live TCP, at a
        # handful of evenly spaced samples, so the way the tool frame EVOLVES over the whole path is
        # visible at a glance - a single moving TCP frame only ever shows one instant of it.
        n_frames = 6
        arm_f = max(12.0, 0.040 * scene_radius)
        r_f = max(1.4, 0.28 * tcp_radius)
        for j in range(n_frames):
            k = int(round(j * (len(fk) - 1) / (n_frames - 1)))
            f = fk[k]
            p = np.array(f[:3], dtype=float)
            R = rotmat_zyx(f[3:])
            for ax, axis_name, mat in ((0, "x", "axis_x"), (1, "y", "axis_y"), (2, "z", "axis_z")):
                tip = p + arm_f * R[:, ax]
                xml.append('    <geom name="frame_%d_%s" type="capsule" fromto="%s %s" size="%.6g" '
                           'material="%s" contype="0" conaffinity="0"/>'
                           % (k, axis_name, fmt_vec(p), fmt_vec(tip), r_f, mat))

    # the path's CORNERS: one white dot per straight leg, so the shape of the motion reads even when
    # the path has 70 legs (an arc is made of many tiny legs and gets no marker of its own)
    for k, leg in enumerate((robot.get("path", {}) or {}).get("legs") or []):
        if leg.get("kind") != "line":
            continue
        xml.append('    <geom name="via_%d" type="sphere" material="via_dot" contype="0" '
                   'conaffinity="0" pos="%.6g %.6g %.6g" size="%.6g"/>'
                   % (k, leg["x"], leg["y"], leg["z"], r_via))
    xml.append('  </worldbody>')
    xml.append('</mujoco>')
    return "\n".join(xml) + "\n"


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
    """Free camera that frames the WHOLE swept volume (distance from camera_distance)."""
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = center
    cam.distance = camera_distance(radius)
    cam.azimuth = CAM_AZIMUTH
    cam.elevation = CAM_ELEVATION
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


def play_gui(model, data, links, traj, fps, title, center, radius):
    """Interactive playback: the trajectory LOOPS until the user closes the window.

    The window is synced at a fixed ~60 Hz while the animation itself advances at `fps`. The two
    rates are deliberately decoupled: syncing once per animation frame would leave long gaps at a
    low `fps`, and a window that is not synced often enough can be torn down by the compositor
    (observed under WSLg, whose GL stack falls back to software rendering).

    The camera is set explicitly (lookat / distance / azimuth / elevation): ``launch_passive``
    starts from MuJoCo's default free camera, which is far too close for these models and cropped
    the robot. ``distance`` is derived from the measured swept volume (see camera_distance), so the
    whole robot is visible from the very first frame.

    The caller falls back to offscreen rendering when this raises.
    """
    sync_period = 1.0 / 60.0
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        viewer.cam.lookat[:] = center
        viewer.cam.distance = camera_distance(radius)
        viewer.cam.azimuth = CAM_AZIMUTH
        viewer.cam.elevation = CAM_ELEVATION
        try:
            viewer.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150, title, "")])
        except Exception:
            pass
        print("    窗口已打开：轨迹循环播放；鼠标左键旋转 / 右键平移 / 滚轮缩放；"
              "关闭窗口后继续下一个机型")
        frame_period = 1.0 / max(fps, 1)
        loop_len = frame_period * len(traj)
        t_anim = 0.0
        last = time.time()
        while viewer.is_running():
            now = time.time()
            t_anim = (t_anim + (now - last)) % loop_len
            last = now
            set_qpos(model, data, links, traj[min(int(t_anim / frame_period), len(traj) - 1)])
            viewer.sync()
            rest = sync_period - (time.time() - now)
            if rest > 0:
                time.sleep(rest)


# --------------------------------------------------------------------------- main


def parse_args(argv):
    ap = argparse.ArgumentParser(
        description="用 MuJoCo 渲染 robospace 的 MDH 模型与轨迹，并交叉验证正运动学",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "robot id 与 demo 的对照（JSON 的 demos 字段）：\n"
            "  demo_ur5       -> ur5                 Universal Robots UR5（6R）\n"
            "  demo_iiwa7     -> iiwa7 iiwa3         KUKA LBR iiwa 7 R800（7R）+ 其前 3 关节子链\n"
            "  demo_puma560   -> puma560 puma560_tool Unimation PUMA 560（标准 DH 转换）\n"
            "  demo_scara     -> scara4              AdeptOne SCARA（RRPR）\n"
            "  demo_cartesian -> cartesian3          三轴直角坐标机器人\n"
        ),
    )
    ap.add_argument("--model-json", default="build/mj_export.json", help="mj_export 生成的 JSON")
    ap.add_argument("--out-dir", default="build/mujoco", help="产物目录（默认 build/mujoco）")
    ap.add_argument("--robot-dir", default=str(ROBOT_DIR),
                    help="机器人描述文件目录（默认 demo/robot，每个机型一个 <id>.xml）")
    ap.add_argument("--write-robots", action="store_true",
                    help="根据库的模型重新生成 demo/robot/<id>.xml 后退出（不需要 MuJoCo）")
    ap.add_argument("--check-robots", action="store_true",
                    help="校验 demo/robot/<id>.xml 与库的模型是否一致（漂移检查）后退出")
    ap.add_argument("--robot", action="append", default=None,
                    help="只渲染指定机器人 id，可重复；默认全部")
    ap.add_argument("--demo", default=None,
                    help="只渲染某个 demo 覆盖的机型，接受 demo_ur5 或 ur5 两种写法")
    ap.add_argument("--list", action="store_true", help="列出所有机型及其所属 demo 后退出")
    ap.add_argument("--frames", type=int, default=None, help="动画帧数（默认约 9s，便于观看）")
    ap.add_argument("--fps", type=int, default=None, help="动画帧率（默认 20，动画约 9s）")
    ap.add_argument("--gui", action="store_true",
                    help="打开交互窗口循环播放（demo/run_demo.py 在检测到显示时会自动启用）")
    ap.add_argument("--width", type=int, default=640, help="渲染宽度（默认 640）")
    ap.add_argument("--height", type=int, default=480, help="渲染高度（默认 480）")
    return ap.parse_args(argv)


def write_robots(robots, robot_dir):
    """(Re)generate demo/robot/<id>.xml from the library model; returns the file count.

    A hand-authored (mesh-based) description is left untouched: the generated primitive model must
    never overwrite an external one (see is_hand_authored).
    """
    robot_dir = Path(robot_dir)
    robot_dir.mkdir(parents=True, exist_ok=True)
    for r in robots:
        path = robot_dir / (r["name"] + ".xml")
        if path.is_file() and is_hand_authored(path.read_text(encoding="utf-8")):
            print("  跳过 %s（手工/网格描述，不覆盖）" % path)
            continue
        text = build_robot_xml(r)
        if path.is_file():
            state = "不变" if path.read_text(encoding="utf-8") == text else "更新"
        else:
            state = "新建"
        path.write_text(text, encoding="utf-8")
        print("  %s %s" % (state, path))
    return len(robots)


def check_robots(robots, robot_dir):
    """Verify the committed robot descriptions still match the library model (drift check)."""
    robot_dir = Path(robot_dir)
    bad = []
    for r in robots:
        path = robot_dir / (r["name"] + ".xml")
        if not path.is_file():
            print("  缺失   %s" % path)
            bad.append(r["name"])
            continue
        text = path.read_text(encoding="utf-8")
        if is_hand_authored(text):
            print("  跳过   %s（手工/网格描述）" % path)
            continue
        ok = text == build_robot_xml(r)
        print("  %s %s" % ("一致  " if ok else "不一致", path))
        if not ok:
            bad.append(r["name"])
    return bad


def list_robots(robots, demos, json_path, robot_dir):
    """Print the robot / demo catalogue on stdout and return 0 (does not need MuJoCo)."""
    print("================ robospace MuJoCo demo：机型 / demo 清单 ================")
    print(f"模型 JSON: {json_path}")
    print(f"描述目录 : {robot_dir}（每个机型一个 <id>.xml，MuJoCo MJCF）")
    print(f"机型 " + str(len(robots)) + " 个，demo " + str(len(demos)) + " 个\n")
    print(f"{'robot id':<14}{'demo':<16}{'运动方式':<10}{'任务维数':>8}{'关节数':>8}  描述文件")
    for r in robots:
        motion = "关节空间" if r.get("motion") == "joint_space" else "点到点IK"
        desc = Path(robot_dir) / (r["name"] + ".xml")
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

    # --list / --write-robots / --check-robots need only the JSON, so they run before MuJoCo
    # is imported and do not need a GL backend
    if args.list:
        return list_robots(all_robots, demos, json_path, args.robot_dir)

    if args.robot and args.demo:
        sys.stderr.write("错误: --robot 与 --demo 不能同时使用（--demo 已代表一组机型）\n")
        return 2

    if args.write_robots:
        print("================ 生成机器人描述文件（demo/robot/<id>.xml，MuJoCo MJCF）================")
        print(f"来源（库的模型）: {json_path}")
        print(f"输出目录        : {args.robot_dir}\n")
        n = write_robots(all_robots, args.robot_dir)
        print(f"\n共 {n} 个机型；每个机型一个独立的描述文件。")
        print("提示: 这些文件是库的模型在 MuJoCo 格式下的投影，提交前请用 --check-robots 复核。")
        return 0

    if args.check_robots:
        print("================ 校验机器人描述文件与库的模型是否一致 ================")
        print(f"来源（库的模型）: {json_path}")
        print(f"描述目录        : {args.robot_dir}\n")
        bad = check_robots(all_robots, args.robot_dir)
        if bad:
            print("\n不一致的机型: %s" % ", ".join(bad))
            print("  说明: demo/robot/<id>.xml 已经落后于库的模型，请运行 --write-robots 重新生成。")
            return 1
        print("\n全部 %d 个机型与库的模型一致（无漂移）。" % len(all_robots))
        return 0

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
                "  提示: --demo 接受 demo_ur5 或 ur5 两种写法\n")
            return 2
    if not robots:
        sys.stderr.write("错误: 没有可渲染的机器人\n")
        return 2

    load_mujoco()

    fps = args.fps if args.fps else 20
    frames = args.frames if args.frames else max(2, int(round(9.0 * fps)))

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    scope = ("全部机型" if not (args.robot or args.demo)
             else (f"demo {args.demo}" if args.demo else "指定机型"))
    print("================ MuJoCo 渲染 robospace 模型/轨迹 ================")
    print(f"模型 JSON   : {json_path}")
    print(f"机器人描述  : {args.robot_dir}/<id>.xml（MuJoCo MJCF，每个机型一个文件）")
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
        motion = robot.get("motion", "point_to_point")
        motion_cn = "关节空间演示（无笛卡尔目标）" if motion == "joint_space" else "工具路径跟踪 + IK"
        path_info = robot.get("path", {}) or {}
        print(f"[{name}] demo={robot.get('demo', '?')}，{motion_cn}，"
              f"关节数 {len(links)}，任务维数 {robot['task_dim']}，路点 {traj.shape[0]}")
        print(f"    机型: {robot.get('model', {}).get('which', '?')}")
        print(f"    路径: {path_info.get('description', '')}")
        p_init, p_tgt = robot.get("initial_pose"), robot.get("target_pose")
        if path_info.get("length_mm"):
            print("    TCP 路径: %.0f mm（%d 段，包围盒对角 %.0f mm）"
                  % (path_info["length_mm"], len(path_info.get("legs") or []),
                     path_info.get("bounding_box_mm", 0.0)))
        if p_init and p_tgt:
            d = math.dist(p_init[:3], p_tgt[:3])
            print(f"    初始位姿 -> 路径终点: 直线距离 {d:.1f} mm")
        elif p_init:
            print("    初始位姿: 已标注（绿方块）；本机型无笛卡尔路径，因此没有红方块")
        print("    标记: 绿方块 = 初始位姿，红方块 = 路径终点；黄点 + 红/绿/蓝三轴坐标系 = TCP 工具坐标系"
              "（相位随运动实时转动，沿途另有 6 个稀疏姿态坐标系）；白点 = 路径拐点，淡蓝带 = TCP 轨迹")

        # ---- the robot description comes from demo/robot/<id>.xml (one file per robot type)
        robot_file = Path(args.robot_dir) / f"{name}.xml"
        if not robot_file.is_file():
            sys.stderr.write(
                f"错误: 找不到机器人描述文件 {robot_file}\n"
                f"  请先生成: uv run demo/run_demo.py --write-robots\n")
            failures.append(name)
            continue
        robot_xml = robot_file.read_text(encoding="utf-8")
        meshdir = robot_meshdir(robot_xml, robot_file)

        # the description must be a VALID standalone MuJoCo model in its own right (it is spliced
        # into the scene below, but it is also meant to be loadable on its own). from_xml_path is
        # used so a hand-authored description resolves its meshes relative to its own directory.
        try:
            mujoco.MjModel.from_xml_path(str(robot_file))
        except Exception as exc:
            sys.stderr.write(f"错误: 机器人描述文件 {robot_file} 自身无法被 MuJoCo 加载: {exc}\n")
            failures.append(name)
            continue

        # ---- pass 1: compile the description inside a scene and measure the swept volume
        try:
            model_probe = mujoco.MjModel.from_xml_string(
                build_scene_xml(robot, robot_xml, floor_z=None, markers=False, meshdir=meshdir))
        except Exception as exc:
            sys.stderr.write(f"错误: 机器人 {name} 的描述文件编译失败（{robot_file}）: {exc}\n")
            failures.append(name)
            continue
        data_probe = mujoco.MjData(model_probe)
        center, radius, min_z = camera_bounds(model_probe, data_probe, links, traj)

        # ---- pass 2: rebuild with the floor below everything that moves, and the markers sized
        # from the measured swept volume (so the TCP dot stays visible on a 3 m path)
        floor_z = min_z - 0.08 * radius - 5.0
        xml = build_scene_xml(robot, robot_xml, floor_z=floor_z, markers=True, scene_radius=radius,
                              meshdir=meshdir)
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
                play_gui(model, data, links, fr, fps, f"robospace / {name}", center, radius)
                print("    交互窗口播放结束")
            except Exception as exc:
                print(f"    交互模式不可用（{exc}），回退到离屏渲染")
            else:
                report.append((name, motion, pos_err, ang_err, None, None, None,
                               path_info.get("length_mm")))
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
        report.append((name, motion, pos_err, ang_err, gif_path, len(imgs), gif_size,
                       path_info.get("length_mm")))

    # ---- summary
    print("\n================ 汇总 ================")
    print(f"{'机器人':<15}{'TCP 路径(mm)':>13}{'位置误差(mm)':>15}{'姿态误差(deg)':>15}   产物")
    for name, motion, pe, ae, path, nfr, size, length in report:
        art = "—（仅交互播放）" if path is None else f"{path.name} ({nfr} 帧, {size / 1024:.0f} KB)"
        if length is None:  # a joint-space demo has no Cartesian path to measure
            print(f"{name:<15}{'关节空间':>13}{pe:>15.3e}{ae:>15.3e}   {art}")
        else:
            print(f"{name:<15}{length:>13.0f}{pe:>15.3e}{ae:>15.3e}   {art}")

    for name in failures:
        print(f"{name:<15}{'失败':>13}")

    print(f"\n总体结论: {len(report)}/{len(robots)} 个机型渲染成功，且 MuJoCo 正运动学与库 fk() "
          f"逐点交叉验证通过"
          f"（最差位置误差 {worst_pos:.3e} mm，最差姿态误差 {worst_ang:.3e} deg；"
          f"判据 位置 < 1e-6 mm 且 姿态 < 1e-6 deg）")
    if failures:
        sys.stderr.write(f"\n有 {len(failures)} 个机器人未成功: {', '.join(failures)}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
